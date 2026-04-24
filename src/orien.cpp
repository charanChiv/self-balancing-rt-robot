/**
 * MPU6050 Axis Identification Test
 * Compile: g++ -o test_axis test_axis.cpp -lpigpiod_if2 -lrt -pthread -lm
 */

#include <iostream>
#include <iomanip>
#include <cmath>
#include <thread>
#include <chrono>
#include <fcntl.h>
#include <unistd.h>
#include <linux/i2c-dev.h>
#include <sys/ioctl.h>

#define MPU6050_ADDR 0x68
#define PWR_MGMT_1   0x6B
#define ACCEL_XOUT_H 0x3B
#define ACCEL_YOUT_H 0x3D
#define ACCEL_ZOUT_H 0x3F

int i2c_fd;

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

int main() {
    const char* filename = "/dev/i2c-1";
    i2c_fd = open(filename, O_RDWR);
    ioctl(i2c_fd, I2C_SLAVE, MPU6050_ADDR);
    write_byte(PWR_MGMT_1, 0x00);
    
    std::cout << "\n========================================" << std::endl;
    std::cout << "MPU6050 AXIS IDENTIFICATION TEST" << std::endl;
    std::cout << "========================================\n" << std::endl;
    
    while (true) {
        double x = read_word(ACCEL_XOUT_H) / 16384.0;
        double y = read_word(ACCEL_YOUT_H) / 16384.0;
        double z = read_word(ACCEL_ZOUT_H) / 16384.0;
        
        double pitch_x = atan2(x, z) * 180.0 / M_PI;
        double pitch_y = atan2(y, z) * 180.0 / M_PI;
        
        std::cout << "\rX-axis pitch: " << std::fixed << std::setprecision(2) << std::setw(7) << pitch_x << "°"
                  << " | Y-axis pitch: " << std::setw(7) << pitch_y << "°"
                  << " | X:" << std::setw(6) << x << "g"
                  << " Y:" << std::setw(6) << y << "g"
                  << " Z:" << std::setw(6) << z << "g  " << std::flush;
        
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
    
    return 0;
}
