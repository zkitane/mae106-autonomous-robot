# MAE 106 Autonomous Pneumatic Self-Steering Robot

Arduino C++ firmware for a team-of-3 autonomous robot with pneumatic hopper propulsion (UC Irvine, MAE 106).

![Robot](robot.jpg)

## What the firmware does
- Straight / turn / hold state machine
- Closed-loop PI heading control with anti-windup, driving a steering servo
- Tilt-compensated heading from an I2C magnetometer and IMU, with hard-iron calibration
- Post-fire blanking window and 7-sample median filter to suppress solenoid-induced magnetometer noise
- Reed-switch wheel odometry for distance

## Hardware
Arduino, Pololu LIS3MDL magnetometer and LSM6 IMU, steering servo, solenoid valve (MOSFET driver), reed switch.

## Repository contents
- `mae106_final/`: final firmware with the noise filter
- `mae106_final_no-filter/`: earlier version without the blanking window and median filter
- `magnetometercalibration/`: min/max calibration sketch; its output values are pasted into the main sketch

## My role
Integrated the robot's PI control; teammates responsible for mechanical components of the robot (propulsion design,  weight distribution, etc.) & electrical components (arduino wiring, battery & solenoid testing, electrical schematics, etc.).

## Challenge
The solenoid corrupted magnetometer readings. I added a blanking window after each fire and a median filter on the heading.

## Libraries
Uses the Pololu LIS3MDL and LSM6 Arduino libraries (see their licenses). Library code is not included here.
