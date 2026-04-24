/**
 * Self-Balancing Robot - C++ Version
 * KALMAN FILTER + PID + LIVE TUNING
 * MPU6050 rotated 90° (parallel to wheels)
 * 300 RPM DC Motors
 * 
 * Compile: g++ -o balance_kalman balance_kalman.cpp -lpigpiod_if2 -lrt -pthread -lm
 * Run: sudo ./balance_kalman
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

#define MPU6050_ADDR 0x68
#define PWR_MGMT_1   0x6B
#define ACCEL_XOUT_H 0x3B
#define ACCEL_ZOUT_H 0x3F
#define GYRO_XOUT_H  0x43

// Motor Pins
#define AIN1  5
#define AIN2  6
#define PWMA  12
#define BIN1  19
#define BIN2  26
#define PWMB  13

// PID Settings - Starting values
double Kp = 8.0;
double Ki = 0.05;
double Kd = 0.3;

// Motor Settings - REVERSED TO FIX DIRECTION
bool LEFT_MOTOR_REVERSED = false;  // Changed to true
bool RIGHT_MOTOR_REVERSED = false; // Changed to true
const int MOTOR_DEADZONE = 8;
const int MAX_MOTOR_POWER = 255;
int MIN_MOVE_PWM = 60;
const int MAX_POWER_CHANGE = 30;

const int LOOP_FREQUENCY = 200;
const double PERIOD = 1.0 / LOOP_FREQUENCY;

// ============================================================
// GLOBAL VARIABLES
// ============================================================
volatile bool running = true;
int pi_handle;
int i2c_fd;
double gyro_offset = 0.0;
int last_left_power = 0;
int last_right_power = 0;
struct termios old_settings;

// ============================================================
// KALMAN FILTER CLASS
// ============================================================
class KalmanFilter {
private:
    double Q_angle;
    double Q_bias;
    double R_measure;
    double angle;
    double bias;
    double rate;
    double P[2][2];
    
public:
    KalmanFilter() {
        Q_angle = 0.001;
        Q_bias = 0.005;
        R_measure = 0.1;
        angle = 0.0;
        bias = 0.0;
        P[0][0] = 0.0;
        P[0][1] = 0.0;
        P[1][0] = 0.0;
        P[1][1] = 0.0;
    }
    
    double update(double accel_angle, double gyro_rate, double dt) {
        rate = gyro_rate - bias;
        angle += dt * rate;
        
        P[0][0] += dt * (dt * P[1][1] - P[0][1] - P[1][0] + Q_angle);
        P[0][1] -= dt * P[1][1];
        P[1][0] -= dt * P[1][1];
        P[1][1] += Q_bias * dt;
        
        double y = accel_angle - angle;
        double S = P[0][0] + R_measure;
        double K[2];
        
        K[0] = P[0][0] / S;
        K[1] = P[1][0] / S;
        
        angle += K[0] * y;
        bias += K[1] * y;
        
        double P00_temp = P[0][0];
        double P01_temp = P[0][1];
        
        P[0][0] -= K[0] * P00_temp;
        P[0][1] -= K[0] * P01_temp;
        P[1][0] -= K[1] * P00_temp;
        P[1][1] -= K[1] * P01_temp;
        
        return angle;
    }
    
    void reset(double initial_angle = 0.0) {
        angle = initial_angle;
        bias = 0.0;
        P[0][0] = 0.0;
        P[0][1] = 0.0;
        P[1][0] = 0.0;
        P[1][1] = 0.0;
    }
    
    double getBias() { return bias; }
};

// ============================================================
// PID CONTROLLER CLASS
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
    
    double getSetpoint() { return setpoint; }
};

// ============================================================
// KEYBOARD INPUT FUNCTIONS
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
// I2C AND SENSOR FUNCTIONS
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

void init_mpu() {
    write_byte(PWR_MGMT_1, 0x00);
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

double get_accel_pitch() {
    double x = read_word(ACCEL_XOUT_H) / 16384.0;
    double z = read_word(ACCEL_ZOUT_H) / 16384.0;
    return atan2(x, z) * 180.0 / M_PI;
}

double get_gyro_rate() {
    int16_t raw = read_word(GYRO_XOUT_H);
    return (raw / 131.0 - gyro_offset);
}

// ============================================================
// MOTOR CONTROL
// ============================================================
void set_motors(double power) {
    if (std::abs(power) < MOTOR_DEADZONE) power = 0;
    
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
    if (std::abs(left_change) > MAX_POWER_CHANGE)
        left = last_left_power + (left_change > 0 ? MAX_POWER_CHANGE : -MAX_POWER_CHANGE);
    if (std::abs(right_change) > MAX_POWER_CHANGE)
        right = last_right_power + (right_change > 0 ? MAX_POWER_CHANGE : -MAX_POWER_CHANGE);
    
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
// DIRECTION TEST
// ============================================================
void test_direction() {
    std::cout << "\n============================================================" << std::endl;
    std::cout << "DIRECTION TEST" << std::endl;
    std::cout << "============================================================" << std::endl;
    std::cout << "Lift robot - wheels off ground!" << std::endl;
    std::cout << "Press Enter...";
    std::cin.ignore();
    std::cin.ignore();
    
    std::cout << "\nTesting FORWARD..." << std::endl;
    set_motors(100);
    std::this_thread::sleep_for(std::chrono::seconds(2));
    set_motors(0);
    
    std::cout << "Did wheels spin FORWARD? (y/n): ";
    char response;
    std::cin >> response;
    std::cin.ignore();
    
    if (response != 'y') {
        std::cout << "Swapping motor directions in code..." << std::endl;
        LEFT_MOTOR_REVERSED = !LEFT_MOTOR_REVERSED;
        RIGHT_MOTOR_REVERSED = !RIGHT_MOTOR_REVERSED;
        std::cout << "LEFT_MOTOR_REVERSED = " << LEFT_MOTOR_REVERSED << std::endl;
        std::cout << "RIGHT_MOTOR_REVERSED = " << RIGHT_MOTOR_REVERSED << std::endl;
        
        std::cout << "\nTesting again..." << std::endl;
        set_motors(100);
        std::this_thread::sleep_for(std::chrono::seconds(2));
        set_motors(0);
    }
    
    std::cout << "\nDirection test complete." << std::endl;
}

// ============================================================
// SIGNAL HANDLER
// ============================================================
void signal_handler(int sig) {
    std::cout << "\n\n🛑 Stopping..." << std::endl;
    running = false;
    set_motors(0);
    tcsetattr(STDIN_FILENO, TCSANOW, &old_settings);
    pigpio_stop(pi_handle);
    close(i2c_fd);
    
    std::cout << "\nFinal settings:" << std::endl;
    std::cout << "  Kp=" << Kp << ", Ki=" << Ki << ", Kd=" << Kd << std::endl;
    std::cout << "  MIN_MOVE_PWM=" << MIN_MOVE_PWM << std::endl;
    
    exit(0);
}

// ============================================================
// MAIN
// ============================================================
int main() {
    signal(SIGINT, signal_handler);
    
    std::cout << "============================================================" << std::endl;
    std::cout << "BALANCING ROBOT - KALMAN + PID + LIVE TUNING" << std::endl;
    std::cout << "============================================================" << std::endl;
    
    // Initialize pigpio
    pi_handle = pigpio_start(NULL, NULL);
    if (pi_handle < 0) {
        std::cerr << "ERROR: Failed to connect to pigpio daemon!" << std::endl;
        return 1;
    }
    
    set_mode(pi_handle, AIN1, PI_OUTPUT);
    set_mode(pi_handle, AIN2, PI_OUTPUT);
    set_mode(pi_handle, PWMA, PI_OUTPUT);
    set_mode(pi_handle, BIN1, PI_OUTPUT);
    set_mode(pi_handle, BIN2, PI_OUTPUT);
    set_mode(pi_handle, PWMB, PI_OUTPUT);
    set_PWM_frequency(pi_handle, PWMA, 1000);
    set_PWM_frequency(pi_handle, PWMB, 1000);
    std::cout << "✓ Motors initialized" << std::endl;
    
    // Initialize MPU6050
    if (!init_i2c()) return 1;
    init_mpu();
    calibrate_gyro();
    std::cout << "✓ MPU6050 initialized" << std::endl;
    
    // Test motor direction
    test_direction();
    
    // Calibrate setpoint
    std::cout << "\n============================================================" << std::endl;
    std::cout << "CALIBRATION" << std::endl;
    std::cout << "============================================================" << std::endl;
    std::cout << "Hold robot UPRIGHT..." << std::endl;
    std::cout << "Press Enter when ready...";
    std::cin.ignore();
    std::cin.ignore();
    
    double sum = 0;
    for (int i = 0; i < 100; i++) {
        sum += get_accel_pitch();
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    double setpoint = sum / 100.0;
    std::cout << "Setpoint: " << std::fixed << std::setprecision(2) << setpoint << "°" << std::endl;
    
    // Initialize Kalman and PID
    KalmanFilter kf;
    kf.reset(setpoint);
    PIDController pid(Kp, Ki, Kd, setpoint);
    
    std::cout << "\n============================================================" << std::endl;
    std::cout << "READY TO BALANCE" << std::endl;
    std::cout << "============================================================" << std::endl;
    std::cout << "PID: Kp=" << Kp << ", Ki=" << Ki << ", Kd=" << Kd << std::endl;
    std::cout << "Min PWM: " << MIN_MOVE_PWM << std::endl;
    std::cout << "\nLIVE TUNING KEYS:" << std::endl;
    std::cout << "  p/P : Kp +/- 0.5" << std::endl;
    std::cout << "  i/I : Ki +/- 0.01" << std::endl;
    std::cout << "  d/D : Kd +/- 0.05" << std::endl;
    std::cout << "  m/M : Min PWM +/- 5" << std::endl;
    std::cout << "  s   : Show current settings" << std::endl;
    std::cout << "\nConnect battery NOW!" << std::endl;
    std::cout << "Press Enter when ready...";
    std::cin.ignore();
    std::cin.ignore();
    
    for (int i = 3; i > 0; i--) {
        std::cout << "  " << i << "..." << std::endl;
        std::this_thread::sleep_for(std::chrono::seconds(1));
    }
    
    std::cout << "\n============================================================" << std::endl;
    std::cout << "BALANCING! Use keys to tune. Ctrl+C to stop" << std::endl;
    std::cout << "============================================================\n" << std::endl;
    
    set_nonblocking();
    
    auto next_loop = std::chrono::steady_clock::now();
    auto start_time = std::chrono::steady_clock::now();
    auto last_print = start_time;
    int loop_count = 0;
    
    while (running) {
        auto now = std::chrono::steady_clock::now();
        if (now < next_loop) {
            std::this_thread::sleep_until(next_loop);
        }
        next_loop += std::chrono::microseconds(static_cast<int>(PERIOD * 1000000));
        
        // LIVE TUNING KEYS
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
                std::cout << "\n========================================" << std::endl;
                std::cout << "CURRENT SETTINGS:" << std::endl;
                std::cout << "  Kp = " << Kp << std::endl;
                std::cout << "  Ki = " << std::fixed << std::setprecision(3) << Ki << std::endl;
                std::cout << "  Kd = " << std::setprecision(2) << Kd << std::endl;
                std::cout << "  Min PWM = " << MIN_MOVE_PWM << std::endl;
                std::cout << "========================================\n" << std::endl;
            }
        }
        
        // Get sensor data
        double accel_pitch = get_accel_pitch();
        double gyro_rate = get_gyro_rate();
        
        // Kalman filter
        double clean_angle = kf.update(accel_pitch, gyro_rate, PERIOD);
        
        // PID control
        double motor_power = pid.update(clean_angle);
        
        // Apply to motors
        set_motors(motor_power);
        
        loop_count++;
        
        // Display
        auto print_now = std::chrono::steady_clock::now();
        if (std::chrono::duration<double>(print_now - last_print).count() >= 0.1) {
            double err = clean_angle - setpoint;
            
            std::cout << "\rAngle: " << std::fixed << std::setprecision(2) << std::setw(7) << clean_angle
                      << "° | Err: " << std::setw(7) << err
                      << "° | Power: " << std::setw(7) << std::setprecision(1) << motor_power
                      << " | Kp:" << std::setw(5) << std::setprecision(1) << Kp
                      << " Ki:" << std::setw(6) << std::setprecision(3) << Ki
                      << " Kd:" << std::setw(5) << std::setprecision(2) << Kd << std::flush;
            
            last_print = print_now;
        }
    }
    
    return 0;
}
