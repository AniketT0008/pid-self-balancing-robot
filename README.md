# PID Self-Balancing Robot

Two-wheel self-balancing robot on ESP32 with an MPU-6050 IMU and L298N motor driver.

Firmware fuses accelerometer + gyro with a complementary filter, then runs a live-tunable PID loop to hold pitch.

## Status

Built and coded end-to-end. Not balancing reliably yet — gearbox motors add backlash/latency, and the two drive motors are mismatched enough that left/right compensation alone is not enough. Next step is swapping to matched direct-drive (or better-matched) motors and retuning.

## Hardware

- ESP32
- MPU-6050 (I2C `0x68`)
- L298N dual H-bridge
- Left motor: `ENA=15`, `IN1=19`, `IN2=18`
- Right motor: `ENB=16`, `IN3=5`, `IN4=17`

## Firmware features

- Complementary filter (`α = 0.98`) for pitch estimate
- PID with serial live tuning: `p`, `i`, `d`, `s` (setpoint)
- Motor deadzone (`MIN_PWM`) + left/right scale factors for mismatch
- LEDC PWM at 5 kHz / 8-bit

## Run

1. Open `firmware/self_balancing_robot/self_balancing_robot.ino` in Arduino IDE (ESP32 board support).
2. Flash, open Serial Monitor at `115200`.
3. Tune with commands like `p15`, `i0.4`, `d2.5`, `s-2.0`.

## Author

Aniket Thakur — [github.com/AniketT0008](https://github.com/AniketT0008)
