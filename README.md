# PID Self-Balancing Robot

A two-wheeled self-balancing robot running on an **ESP32-C3** that reuses the custom **MPU-6050** IMU driver and complementary filter from [IMU-Orientation-Tracker](https://github.com/mofeomolade/IMU-Orientation-Tracker) (`MPU6050_Driver.h`) alongside a closed-loop **PID** controller and PWM motor drive in [src/main.cpp](https://github.com/mofeomolade/PID-Self-Balancing-Robot/tree/main/src).

## Key Specifications

| *Parameter* | *Value* | *Details* |
| ----- | ----- | ----- |
| *Microcontroller* | ESP32-C3 | 8-bit PWM resolution (`analogWriteResolution(8)`), 1 kHz PWM (`analogWriteFrequency(1000)`) |
| *IMU Sensor* | MPU-6050 | I2C bus on `SDA` = GPIO 6, `SCL` = GPIO 7; 14-byte burst read (`0x3B`–`0x48`), 1,000-sample startup offset calibration |
| *Sensor Fusion* | Complementary Filter | `alpha = 0.96` (96% gyro, 4% accel pitch/roll), dynamic `dt` via `micros()`, `GYRO_DEADBAND = 0.3` |
| *Control Loop* | Closed-Loop PID | `KP = 15.3f`, `KI = 4.8f`, `KD = 0.9f` (initialized in `struct PID`), `TARGET_ANGLE = 0`, `MAX_ANGLE = 60` deg cutoff |
| *PWM Scaling* | `MIN_DUTY = 60`, `DUTY_DEADBAND = 15` | Clamped to `[-255, 255]`, mapped above `DUTY_DEADBAND` to `[60, 255]` |
| *Motor Pins* | `ENA` = GPIO 3, `ENB` = GPIO 2 | Direction pins: `IN1` = GPIO 20, `IN2` = GPIO 8, `IN3` = GPIO 9, `IN4` = GPIO 10 |

## Architectural & Design Choices

## 1. ESP32-C3 vs. Arduino Nano ESP32
- Selected a 32-bit **ESP32-C3** platform over an Arduino Nano ESP32.
- *Rationale:* A faster clock and 32-bit processor support a faster PID loop for higher responsiveness to tilt disturbances.

## 2. Reusing Custom IMU Drivers vs. Off-the-Shelf IMU Libraries
- Reused the low-level I2C register read/write functions, startup calibration (`offset_test`), offset/deadband correction (`correct_IMU`), and complementary filter (`filter_IMU`) from [IMU-Orientation-Tracker](https://github.com/mofeomolade/IMU-Orientation-Tracker) (`MPU6050_Driver.h`).
- *Rationale:* Keeps register access, `dt` timing, and angle filtering self-contained without third-party IMU library overhead.

## 3. Pitch-Driven Direction Mapping & Tilt Cutoff
- Evaluates `controller.error = attitude.pitch`, ignores magnitudes `< 2` deg (`controller.error = 0`), maps positive output (`output > 0`, front pointing up) to `drive_backwards` (`IN1` and `IN4` high) and negative output (`output < 0`, front pointing down) to `drive_forward` (`IN2` and `IN3` high), and calls `motor_shutdown()` with `error_sum = 0` when `|pitch| > MAX_ANGLE` (60 deg).
- *Rationale:* Prevents runaway wheel commands once the robot tilts past its recovery angle and resets accumulated error after a cutoff.

## Subsystem Details

## IMU Acquisition & Sensor Fusion (`MPU6050_Driver.h`)
- *I2C & Calibration:* Initializes `Wire` on GPIO 6/7 at 115,200 baud Serial, wakes the **MPU-6050** via `PWR_MGMT_1` (`0x6B`), runs `offset_test()` over 1,000 samples, and seeds initial `pitch` and `roll` from accelerometer trigonometry in `setup()`.
- *Filtering:* Each successful `read_IMU()` call computes `dt` in seconds using `micros()`, applies `correct_IMU()` (offset subtraction and `GYRO_DEADBAND = 0.3`), and updates orientation via `filter_IMU()` (`alpha = 0.96`).

## PID Control & Motor Drive (`src/main.cpp`)
- *PID Computation:* `PID_control()` computes proportional (`KP * error`), integral (`KI * error_sum`), and derivative (`KD * (error - last_error) / dt`) terms, clamping `controller.output` to `[-255, 255]`.
- *Duty Mapping & Actuation:* Applies `DUTY_DEADBAND` (`15`) and linearly scales magnitudes at or above the deadband into `[MIN_DUTY, 255]` (`60`–`255`) before driving `ENA` (GPIO 3) and `ENB` (GPIO 2) at 1 kHz.

## Project Structure & Links
- *Main Firmware:* [src/main.cpp](https://github.com/mofeomolade/PID-Self-Balancing-Robot/tree/main/src) (`setup()`, `loop()`, `PID_control()`, `drive_forward()`, `drive_backwards()`, `motor_shutdown()`)
- *IMU Driver Source:* [IMU-Orientation-Tracker](https://github.com/mofeomolade/IMU-Orientation-Tracker) (`MPU6050_Driver.h` / [IMU-Orientation-Tracker/src/main.cpp](https://github.com/mofeomolade/IMU-Orientation-Tracker/raw/refs/heads/main/src/main.cpp))
- *Project Overview:* [Self-Balancing Robot](http://mofeomolade.github.io/projects)
