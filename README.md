# MPU6050-6-DOF-Orientation-Monitoring
Real-time 6-DOF inertial measurement system interfacing an MPU6050 accelerometer/gyroscope with Arduino Uno over I2C to compute roll, pitch, and yaw angles, validated in Wokwi.
# 6-DOF Orientation Monitoring System (MPU6050 & Arduino)

A real-time inertial measurement and orientation tracking system interfacing an **MPU6050 6-axis IMU** (3-axis accelerometer + 3-axis gyroscope) with an **Arduino Uno** over the **I2C protocol** to compute roll, pitch, and yaw angles, simulated and validated in **Wokwi**.

## Hardware Architecture & Pinout

| MPU6050 Pin | Arduino Uno Pin | Protocol / Function |
| :--- | :--- | :--- |
| **VCC** | `5V` (or `3.3V`) | Power supply |
| **GND** | `GND` | Common ground |
| **SDA** | `A4` (SDA) | I2C bidirectional data line |
| **SCL** | `A5` (SCL) | I2C serial clock line |

## Key Technical Features

* **I2C Register-Level Acquisition:** Communicates with the MPU6050 (default slave address `0x68`) via the Arduino `Wire` library to burst-read raw 16-bit accelerometer ($a_x, a_y, a_z$) and gyroscope ($\omega_x, \omega_y, \omega_z$) registers.
* **Sensor Calibration & Drift Mitigation:** Computes startup zero-rate offsets to minimize gyroscope bias drift and scale-factor errors.
* **Attitude Estimation (Roll, Pitch, Yaw):**
  * **Roll ($\phi$) & Pitch ($\theta$):** Derived from trigonometric gravity vector projections combined with high-frequency angular velocity integration (complementary filter) for smooth, vibration-resistant tilt estimation.
  * **Yaw ($\psi$):** Integrated from $z$-axis angular velocity ($\omega_z$) with deadband noise thresholding.
* **Simulation & Verification:** Fully tested and verified using Wokwi's interactive MPU6050 physics simulator with real-time Serial Plotter telemetry.

## Repository Contents

* `mpu6050_orientation.ino` — Embedded C++ firmware for I2C sensor acquisition, calibration, and attitude computation.
* `wokwi_simulation.png` — Circuit schematic and live telemetry screenshot from Wokwi.

## How to Run

1. Open the circuit in **Wokwi** (or wire an MPU6050 module to an Arduino Uno using `A4`/`A5`).
2. Upload `mpu6050_orientation.ino` via the Arduino IDE (`9600` or `115200` baud).
3. Open **Tools → Serial Plotter** to visualize real-time Roll, Pitch, and Yaw responses as the IMU tilts.

## Author

**Anchit Shrivastava**  
B.Tech in Electrical and Electronics Engineering (Minor in Robotics and Automation)  
National Institute of Technology Calicut (NITC)
