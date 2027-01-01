// Communication layer between the robot and the PC. main.cpp only talks to
// these four functions; which radio sits behind them is chosen at build time
// by the PlatformIO environment (see platformio.ini):
//
//   env:robot_dongle -> src/comms_espnow.cpp    ESP-NOW to the MARPY USB dongle
//   env:esp32dev     -> src/comms_microros.cpp  micro-ROS over your WiFi router
//
// Either way the PC ends up with the same ROS 2 topics:
//
//   /cmd_vel      (geometry_msgs/Twist)        PC -> robot
//   /pid_gains    (std_msgs/Float32MultiArray) PC -> robot  [Kp, Ki, Kd]
//   /joint_states (sensor_msgs/JointState)     robot -> PC
//   /imu          (sensor_msgs/Imu)            robot -> PC
#pragma once

#include <stdbool.h>

// Bring up the link and start listening for commands. Returns true on success.
bool comms_setup();

// Handle incoming commands and link housekeeping. Call once per loop iteration.
void comms_spin_some();

// Tell the comms layer whether the IMU came up (reported in link status).
void comms_set_imu_ok(bool ok);

// Send a wheel state sample (positions in rad, velocities in rad/s).
void comms_publish_joint_state(double left_pos_rad,  double right_pos_rad,
                               double left_vel_radps, double right_vel_radps);

// Send an IMU sample. Accel in m/s^2, gyro in rad/s. Orientation is reported
// as "not provided" on the PC side since the raw MPU6050 has none.
void comms_publish_imu(float ax, float ay, float az,
                       float gx, float gy, float gz);
