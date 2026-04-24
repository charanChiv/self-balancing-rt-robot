/**
 * Self-Balancing Robot - C++ Version (Using pigpiod daemon)
 * MPU6050 rotated 90° (parallel to wheels)
 * 300 RPM DC Motors
 * 
 * Compile: g++ -o balance_robot balance_bot.cpp -lpigpiod_if2 -lrt -pthread -lm
 * Run: sudo ./balance_robot
 */

#include <iostream>
#include <iomanip>
#include <cmath>
#include <csignal>
#include <thread>
#include <chrono>
#include <termios.h>
#include <unistd.h>
#include <fcntl.h>
#include <sys/select.h>
#include <pigpiod_if2.h>
#include <linux/i2c-dev.h>
#include <sys/ioctl.h>

// ============================================================
// CONFIGURATION
// ============================================================

// MPU6050 I2C Address
#define MPU6050_ADDR 0x68

// MPU6050 Registers
#define PWR_MGMT_1   0x6B
#define ACCEL_XOUT_H 0x3B
#define ACCEL_YOUT_H 0x3D
#define ACCEL_ZOUT_H 0x3F
#define GYRO_XOUT_H  0x43

// Motor Pins (TB6612FNG)
#define AIN1  5
#define AIN2  6
#define PWMA  12
#define BIN1  19
#define BIN2  26
#define PWMB  13

// MPU6050 Orientation (rotated 90°)
#define ACCEL_X_SIGN  1
#define ACCEL_Y_SIGN  1
#define ACCEL_Z_SIGN  1
#define GYRO_X_SIGN   1

// Filter Settings
#define ALPHA 0.99
#define ACCEL_LPF_WEIGHT 0.15

// PID Settings - Optimized for 300 RPM motors
double Kp = 8.0;
double Ki = 0.05;
double Kd = 0.3;

// Motor Settings
bool LEFT_MOTOR_REVERSED = true;
bool RIGHT_MOTOR_REVERSED = true;
const int MOTOR_DEADZONE = 8;
const int MAX_MOTOR_POWER = 255;

// 300 RPM Motor Compensation
int MIN_MOVE_PWM = 60;
const int MAX_POWER_CHANGE = 30;

// Control Loop
const int LOOP_FREQUENCY = 200;
const double PERIOD = 1.0 / LOOP_FREQUENCY;

// ============================================================
// GLOBAL VARIABLES
// ============================================================
volatile bool running = true;
int pi_handle;  // pigpio daemon handle
int i2c_fd;
double gyro_offset = 0.0;
double accel_filtered_x = 0.0;
double accel_filtered_y = 0.0;
double accel_filtered_z = 0.0;

int last_left_power = 0;
int last_right_power = 0;

// Terminal settings
struct termios old_settings;

// ============================================================
// SIGNAL HANDLER
// ============================================================
void signal_handler(int sig) {
    std::cout << "\n\n🛑 Stopping motors..." << std::endl;
    running = false;
    
    // Stop motors
    gpio_write(pi_handle, AIN1, 0);
    gpio_write(pi_handle, AIN2, 0);
    gpio_write(pi_handle, BIN1, 0);
    gpio_write(pi_handle, BIN2, 0);
    set_PWM_dutycycle(pi_handle, PWMA, 0);
    set_PWM_dutycycle(pi_handle, PWMB, 0);
    
    // Restore terminal
    tcsetattr(STDIN_FILENO, TCSANOW, &old_settings);
    
    pigpio_stop(pi_handle);
    close(i2c_fd);
    
    std::cout << "✓ Motors stopped" << std::endl;
    std::cout << "\nFinal settings: Kp=" << Kp << ", Ki=" << Ki << ", Kd=" << Kd << std::endl;
    std::cout << "MIN_MOVE_PWM=" << MIN_MOVE_PWM << std::endl;
    
    exit(0);
}

// ============================================================
// I2C FUNCTIONS
// ============================================================
bool init_i2c() {
    const char* filename = "/dev/i2c-1";
    if ((i2c_fd = open(filename, O_RDWR)) < 0) {
        std::cerr << "Failed to open i2c bus" << std::endl;
        return false;
    }
    
    if (ioctl(i2c_fd, I2C_SLAVE, MPU6050_ADDR) < 0) {
        std::cerr << "Failed to acquire bus access" << std::endl;
        return false;
    }
    
    return true;
}

void write_byte(uint8_t reg, uint8_t data) {
    uint8_t buf[2] = {reg, data};
    write(i2c_fd, buf, 2);
}

int16_t read_word(uint8_t reg) {
    uint8_t buf[2];
    write(i2c_fd, &reg, 1);
    read(i2c_fd, buf, 2);
    return (buf[0] << 8) | buf[1];
}

// ============================================================
// MPU6050 FUNCTIONS
// ============================================================
void init_mpu() {
    write_byte(PWR_MGMT_1, 0x00);  // Wake up MPU6050
}

void calibrate_gyro() {
    std::cout << "Calibrating gyroscope... " << std::flush;
    
    double sum = 0;
    for (int i = 0; i < 100; i++) {
        int16_t raw = read_word(GYRO_XOUT_H);
        sum += raw / 131.0;
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    gyro_offset = sum / 100.0;
    
    std::cout << "Done (offset: " << std::fixed << std::setprecision(2) 
              << gyro_offset << "°/s)" << std::endl;
}

double get_pitch() {
    double x = (read_word(ACCEL_XOUT_H) / 16384.0) * ACCEL_X_SIGN;
    double y = (read_word(ACCEL_YOUT_H) / 16384.0) * ACCEL_Y_SIGN;
    double z = (read_word(ACCEL_ZOUT_H) / 16384.0) * ACCEL_Z_SIGN;
    
    accel_filtered_x = ACCEL_LPF_WEIGHT * x + (1 - ACCEL_LPF_WEIGHT) * accel_filtered_x;
    accel_filtered_y = ACCEL_LPF_WEIGHT * y + (1 - ACCEL_LPF_WEIGHT) * accel_filtered_y;
    accel_filtered_z = ACCEL_LPF_WEIGHT * z + (1 - ACCEL_LPF_WEIGHT) * accel_filtered_z;
    
    return atan2(accel_filtered_x, accel_filtered_z) * 180.0 / M_PI;
}

double get_gyro_x() {
    int16_t raw = read_word(GYRO_XOUT_H);
    return (raw / 131.0 - gyro_offset) * GYRO_X_SIGN;
}

// ============================================================
// COMPLEMENTARY FILTER
// ============================================================
class ComplementaryFilter {
private:
    double alpha;
    double angle;
    std::chrono::steady_clock::time_point last_time;
    
public:
    ComplementaryFilter(double a = ALPHA) : alpha(a), angle(0.0) {
        last_time = std::chrono::steady_clock::now();
    }
    
    double update(double accel_angle, double gyro_rate) {
        auto now = std::chrono::steady_clock::now();
        double dt = std::chrono::duration<double>(now - last_time).count();
        last_time = now;
        
        if (dt > 0 && dt < 0.1) {
            angle = alpha * (angle + gyro_rate * dt) + (1 - alpha) * accel_angle;
        }
        return angle;
    }
    
    void reset(double a = 0.0) {
        angle = a;
        last_time = std::chrono::steady_clock::now();
    }
};

// ============================================================
// PID CONTROLLER
// ============================================================
class PIDController {
private:
    double kp, ki, kd;
    double setpoint;
    double prev_error;
    double integral;
    std::chrono::steady_clock::time_point last_time;
    const double integral_limit = 30.0;
    
public:
    PIDController(double p, double i, double d, double sp) 
        : kp(p), ki(i), kd(d), setpoint(sp), prev_error(0.0), integral(0.0) {
        last_time = std::chrono::steady_clock::now();
    }
    
    double update(double measurement) {
        auto now = std::chrono::steady_clock::now();
        double dt = std::chrono::duration<double>(now - last_time).count();
        last_time = now;
        
        if (dt <= 0 || dt > 0.1) return 0.0;
        
        double error = setpoint - measurement;
        
        double p_term = kp * error;
        
        integral += error * dt;
        if (integral > integral_limit) integral = integral_limit;
        if (integral < -integral_limit) integral = -integral_limit;
        double i_term = ki * integral;
        
        double d_term = kd * (error - prev_error) / dt;
        prev_error = error;
        
        double output = p_term + i_term + d_term;
        
        if (output > MAX_MOTOR_POWER) output = MAX_MOTOR_POWER;
        if (output < -MAX_MOTOR_POWER) output = -MAX_MOTOR_POWER;
        
        return output;
    }
    
    void update_gains(double p, double i, double d) {
        kp = p;
        ki = i;
        kd = d;
    }
    
    void reset() {
        prev_error = 0.0;
        integral = 0.0;
        last_time = std::chrono::steady_clock::now();
    }
};

// ============================================================
// MOTOR CONTROL
// ============================================================
void set_motors(double power) {
    if (std::abs(power) < MOTOR_DEADZONE) {
        power = 0;
    }
    
    int pwm;
    if (power > 0) {
        pwm = MIN_MOVE_PWM + (power * (255 - MIN_MOVE_PWM) / 255);
        if (pwm > 255) pwm = 255;
    } else if (power < 0) {
        pwm = -MIN_MOVE_PWM + (power * (255 - MIN_MOVE_PWM) / 255);
        if (pwm < -255) pwm = -255;
    } else {
        pwm = 0;
    }
    
    int left = LEFT_MOTOR_REVERSED ? -pwm : pwm;
    int right = RIGHT_MOTOR_REVERSED ? -pwm : pwm;
    
    int left_change = left - last_left_power;
    int right_change = right - last_right_power;
    
    if (std::abs(left_change) > MAX_POWER_CHANGE) {
        left = last_left_power + (left_change > 0 ? MAX_POWER_CHANGE : -MAX_POWER_CHANGE);
    }
    if (std::abs(right_change) > MAX_POWER_CHANGE) {
        right = last_right_power + (right_change > 0 ? MAX_POWER_CHANGE : -MAX_POWER_CHANGE);
    }
    
    last_left_power = left;
    last_right_power = right;
    
    // Left motor
    if (left > 0) {
        gpio_write(pi_handle, AIN1, 1);
        gpio_write(pi_handle, AIN2, 0);
        set_PWM_dutycycle(pi_handle, PWMA, left);
    } else if (left < 0) {
        gpio_write(pi_handle, AIN1, 0);
        gpio_write(pi_handle, AIN2, 1);
        set_PWM_dutycycle(pi_handle, PWMA, -left);
    } else {
        gpio_write(pi_handle, AIN1, 0);
        gpio_write(pi_handle, AIN2, 0);
        set_PWM_dutycycle(pi_handle, PWMA, 0);
    }
    
    // Right motor
    if (right > 0) {
        gpio_write(pi_handle, BIN1, 1);
        gpio_write(pi_handle, BIN2, 0);
        set_PWM_dutycycle(pi_handle, PWMB, right);
    } else if (right < 0) {
        gpio_write(pi_handle, BIN1, 0);
        gpio_write(pi_handle, BIN2, 1);
        set_PWM_dutycycle(pi_handle, PWMB, -right);
    } else {
        gpio_write(pi_handle, BIN1, 0);
        gpio_write(pi_handle, BIN2, 0);
        set_PWM_dutycycle(pi_handle, PWMB, 0);
    }
}

// ============================================================
// KEYBOARD INPUT
// ============================================================
char get_key() {
    struct timeval tv = {0, 0};
    fd_set fds;
    FD_ZERO(&fds);
    FD_SET(STDIN_FILENO, &fds);
    
    if (select(STDIN_FILENO + 1, &fds, NULL, NULL, &tv) > 0) {
        char c;
        read(STDIN_FILENO, &c, 1);
        return c;
    }
    return 0;
}

void set_nonblocking() {
    tcgetattr(STDIN_FILENO, &old_settings);
    struct termios new_settings = old_settings;
    new_settings.c_lflag &= ~(ICANON | ECHO);
    tcsetattr(STDIN_FILENO, TCSANOW, &new_settings);
}

// ============================================================
// TESTS
// ============================================================
void test_sensor() {
    std::cout << "\n============================================================" << std::endl;
    std::cout << "SENSOR ORIENTATION TEST" << std::endl;
    std::cout << "============================================================" << std::endl;
    std::cout << "\nTilt robot FORWARD - angle should CHANGE" << std::endl;
    std::cout << "Tilt robot SIDEWAYS - angle should NOT change much" << std::endl;
    std::cout << "\nTesting for 5 seconds...\n" << std::endl;
    
    for (int i = 0; i < 50; i++) {
        double pitch = get_pitch();
        std::cout << "\rPitch: " << std::fixed << std::setprecision(2) 
                  << std::setw(7) << pitch << "°" << std::flush;
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
    
    std::cout << "\n\nPress Enter to continue...";
    std::cin.ignore();
    std::cin.ignore();
}

void test_motors() {
    std::cout << "\n============================================================" << std::endl;
    std::cout << "MOTOR DIRECTION TEST" << std::endl;
    std::cout << "============================================================" << std::endl;
    std::cout << "Lift robot so wheels are off the ground!" << std::endl;
    std::cout << "Press Enter when ready...";
    std::cin.ignore();
    std::cin.ignore();
    
    int test_pwm = MIN_MOVE_PWM + 30;
    
    std::cout << "\nTesting FORWARD command (+" << test_pwm << " power)" << std::endl;
    std::cout << "Wheels should spin FORWARD" << std::endl;
    set_motors(test_pwm);
    std::this_thread::sleep_for(std::chrono::milliseconds(1500));
    set_motors(0);
    
    std::this_thread::sleep_for(std::chrono::milliseconds(500));
    
    std::cout << "\nTesting BACKWARD command (-" << test_pwm << " power)" << std::endl;
    std::cout << "Wheels should spin BACKWARD" << std::endl;
    set_motors(-test_pwm);
    std::this_thread::sleep_for(std::chrono::milliseconds(1500));
    set_motors(0);
    
    std::cout << "\n============================================================" << std::endl;
    std::cout << "Press Enter to continue...";
    std::cin.ignore();
    std::cin.ignore();
}

// ============================================================
// MAIN
// ============================================================
int main() {
    std::cout << "============================================================" << std::endl;
    std::cout << "SELF-BALANCING ROBOT - C++ VERSION" << std::endl;
    std::cout << "MPU6050 Rotated 90° - PARALLEL TO WHEELS" << std::endl;
    std::cout << "============================================================" << std::endl;
    
    // Set signal handler
    signal(SIGINT, signal_handler);
    
    // Connect to pigpio daemon
    pi_handle = pigpio_start(NULL, NULL);
    if (pi_handle < 0) {
        std::cerr << "ERROR: Failed to connect to pigpio daemon!" << std::endl;
        std::cerr << "Run: sudo pigpiod" << std::endl;
        return 1;
    }
    std::cout << "✓ Connected to pigpio daemon" << std::endl;
    
    // Setup motors
    set_mode(pi_handle, AIN1, PI_OUTPUT);
    set_mode(pi_handle, AIN2, PI_OUTPUT);
    set_mode(pi_handle, PWMA, PI_OUTPUT);
    set_mode(pi_handle, BIN1, PI_OUTPUT);
    set_mode(pi_handle, BIN2, PI_OUTPUT);
    set_mode(pi_handle, PWMB, PI_OUTPUT);
    
    gpio_write(pi_handle, AIN1, 0);
    gpio_write(pi_handle, AIN2, 0);
    gpio_write(pi_handle, BIN1, 0);
    gpio_write(pi_handle, BIN2, 0);
    
    set_PWM_frequency(pi_handle, PWMA, 1000);
    set_PWM_frequency(pi_handle, PWMB, 1000);
    std::cout << "✓ Motors initialized" << std::endl;
    
    // Initialize I2C and MPU6050
    if (!init_i2c()) {
        std::cerr << "ERROR: I2C initialization failed!" << std::endl;
        return 1;
    }
    init_mpu();
    calibrate_gyro();
    std::cout << "✓ MPU6050 initialized" << std::endl;
    
    // Run tests
    test_sensor();
    test_motors();
    
    // Calibration
    std::cout << "\n============================================================" << std::endl;
    std::cout << "CALIBRATION" << std::endl;
    std::cout << "============================================================" << std::endl;
    std::cout << "\nHold robot UPRIGHT at true balance point" << std::endl;
    std::cout << "Press Enter when ready...";
    std::cin.ignore();
    std::cin.ignore();
    
    double sum = 0;
    for (int i = 0; i < 100; i++) {
        sum += get_pitch();
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    double setpoint = sum / 100.0;
    std::cout << "Setpoint: " << std::fixed << std::setprecision(2) << setpoint << "°" << std::endl;
    
    // Initialize controllers
    ComplementaryFilter cf;
    cf.reset(setpoint);
    PIDController pid(Kp, Ki, Kd, setpoint);
    
    std::cout << "\n============================================================" << std::endl;
    std::cout << "READY TO BALANCE" << std::endl;
    std::cout << "============================================================" << std::endl;
    std::cout << "PID: Kp=" << Kp << ", Ki=" << Ki << ", Kd=" << Kd << std::endl;
    std::cout << "Setpoint: " << setpoint << "°" << std::endl;
    std::cout << "Min PWM: " << MIN_MOVE_PWM << std::endl;
    std::cout << "\nControls:" << std::endl;
    std::cout << "  p/P : Kp +/- (0.5)" << std::endl;
    std::cout << "  i/I : Ki +/- (0.01)" << std::endl;
    std::cout << "  d/D : Kd +/- (0.05)" << std::endl;
    std::cout << "  m/M : Min PWM +/- (5)" << std::endl;
    std::cout << "  s   : Show settings" << std::endl;
    std::cout << "\nTuning Guide for 300 RPM Motors:" << std::endl;
    std::cout << "  - Falls slowly: Press 'p' (increase Kp)" << std::endl;
    std::cout << "  - Oscillates: Press 'd' (increase Kd)" << std::endl;
    std::cout << "  - Jitters: Press 'D' (decrease Kd)" << std::endl;
    std::cout << "  - Drifts: Press 'i' (increase Ki)" << std::endl;
    std::cout << "  - Rushes: Press 'P' (decrease Kp)" << std::endl;
    std::cout << "\nConnect battery NOW!" << std::endl;
    std::cout << "Press Enter when ready...";
    std::cin.ignore();
    std::cin.ignore();
    
    for (int i = 3; i > 0; i--) {
        std::cout << "  " << i << "..." << std::endl;
        std::this_thread::sleep_for(std::chrono::seconds(1));
    }
    
    std::cout << "\n============================================================" << std::endl;
    std::cout << "BALANCING! Ctrl+C to stop" << std::endl;
    std::cout << "============================================================\n" << std::endl;
    
    set_nonblocking();
    
    auto next_loop = std::chrono::steady_clock::now();
    int loop_count = 0;
    auto start_time = std::chrono::steady_clock::now();
    auto last_print = start_time;
    double max_power = 0;
    
    while (running) {
        auto now = std::chrono::steady_clock::now();
        if (now < next_loop) {
            std::this_thread::sleep_until(next_loop);
        }
        next_loop += std::chrono::microseconds(static_cast<int>(PERIOD * 1000000));
        
        char key = get_key();
        if (key) {
            if (key == 'p') {
                Kp += 0.5;
                pid.update_gains(Kp, Ki, Kd);
                std::cout << "\nKp = " << Kp << std::endl;
            } else if (key == 'P') {
                Kp = std::max(0.5, Kp - 0.5);
                pid.update_gains(Kp, Ki, Kd);
                std::cout << "\nKp = " << Kp << std::endl;
            } else if (key == 'i') {
                Ki += 0.01;
                pid.update_gains(Kp, Ki, Kd);
                std::cout << "\nKi = " << std::fixed << std::setprecision(3) << Ki << std::endl;
            } else if (key == 'I') {
                Ki = std::max(0.0, Ki - 0.01);
                pid.update_gains(Kp, Ki, Kd);
                std::cout << "\nKi = " << std::fixed << std::setprecision(3) << Ki << std::endl;
            } else if (key == 'd') {
                Kd += 0.05;
                pid.update_gains(Kp, Ki, Kd);
                std::cout << "\nKd = " << std::fixed << std::setprecision(2) << Kd << std::endl;
            } else if (key == 'D') {
                Kd = std::max(0.0, Kd - 0.05);
                pid.update_gains(Kp, Ki, Kd);
                std::cout << "\nKd = " << std::fixed << std::setprecision(2) << Kd << std::endl;
            } else if (key == 'm') {
                MIN_MOVE_PWM = std::min(100, MIN_MOVE_PWM + 5);
                std::cout << "\nMin PWM = " << MIN_MOVE_PWM << std::endl;
            } else if (key == 'M') {
                MIN_MOVE_PWM = std::max(40, MIN_MOVE_PWM - 5);
                std::cout << "\nMin PWM = " << MIN_MOVE_PWM << std::endl;
            } else if (key == 's') {
                std::cout << "\nKp=" << Kp << ", Ki=" << std::fixed << std::setprecision(3) << Ki 
                          << ", Kd=" << std::setprecision(2) << Kd 
                          << ", MinPWM=" << MIN_MOVE_PWM << std::endl;
            }
        }
        
        double accel = get_pitch();
        double gyro = get_gyro_x();
        
        double angle = cf.update(accel, gyro);
        double power = pid.update(angle);
        
        if (std::abs(power) > max_power) {
            max_power = std::abs(power);
        }
        
        set_motors(power);
        
        loop_count++;
        
        auto print_now = std::chrono::steady_clock::now();
        if (std::chrono::duration<double>(print_now - last_print).count() >= 0.1) {
            double err = angle - setpoint;
            
            std::cout << "\rAngle: " << std::fixed << std::setprecision(2) << std::setw(7) << angle
                      << "° | Err: " << std::setw(7) << err
                      << "° | Power: " << std::setw(7) << std::setprecision(1) << power
                      << " | Kp:" << std::setw(5) << Kp 
                      << " Ki:" << std::setw(6) << std::setprecision(3) << Ki
                      << " Kd:" << std::setw(5) << std::setprecision(2) << Kd << std::flush;
            
            last_print = print_now;
        }
    }
    
    return 0;
}
