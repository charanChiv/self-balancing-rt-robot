# Real-Time Self-Balancing Robot on PREEMPT_RT Linux

A single-axis self-balancing robot built on Raspberry Pi 4 to explore
deterministic real-time control under embedded Linux. Features both a
classical PID controller and a Kalman filter-based orientation estimator
for improved stability under vibration.


## Hardware

| Component          | Purpose                       |
|--------------------|-------------------------------|
| Raspberry Pi 4     | Main compute (PREEMPT_RT)     |
| MPU6050 IMU        | Tilt sensing (I2C)            |
| DC motor + driver  | Actuation                     |
| USB-UART adapter   | Telemetry and debugging       |

