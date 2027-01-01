// MARPY firmware entry point. All real work lives in:
//   pid.{h,cpp}       generic PID controller used by motors
//   motors.{h,cpp}    motor PWM, encoders, EMA + per-wheel PID
//   imu.{h,cpp}       MPU6050 driver
//   comms.h           link to the PC; implemented by comms_espnow.cpp (USB
//                     dongle) or comms_microros.cpp (WiFi + micro-ROS),
//                     picked by the PlatformIO environment
//
// main() just wires those modules together and runs the publish timers.
#include <Arduino.h>

#include "motors.h"
#include "imu.h"
#include "comms.h"

static const uint32_t JOINT_STATE_PUB_INTERVAL_MS = 50;  // 20 Hz
static const uint32_t IMU_PUB_INTERVAL_MS         = 20;  // 50 Hz

void setup() {
  Serial.begin(115200);
  delay(200);

  motors_setup();

  if (!comms_setup()) {
    Serial.println("[Setup] comms init failed; halting");
    while (true) delay(1000);
  }

  if (imu_setup()) {
    Serial.println("[IMU] MPU6050 ready");
  } else {
    Serial.println("[IMU] MPU6050 init FAILED; continuing without IMU");
  }
  comms_set_imu_ok(imu_initialized);

  Serial.println("[Setup] Ready: sub /cmd_vel /pid_gains, pub /joint_states /imu");
}

void loop() {
  comms_spin_some();
  motors_update();

  // Publish joint state at ~20 Hz.
  static uint32_t last_js_ms = 0;
  if (millis() - last_js_ms >= JOINT_STATE_PUB_INTERVAL_MS) {
    last_js_ms = millis();
    comms_publish_joint_state(
      motors_left_position_rad(),  motors_right_position_rad(),
      motors_left_velocity_radps(), motors_right_velocity_radps());
  }

  // Publish IMU at ~50 Hz (only if the chip came up).
  static uint32_t last_imu_ms = 0;
  if (imu_initialized && millis() - last_imu_ms >= IMU_PUB_INTERVAL_MS) {
    last_imu_ms = millis();
    float ax, ay, az, gx, gy, gz;
    imu_read(&ax, &ay, &az, &gx, &gy, &gz);
    comms_publish_imu(ax, ay, az, gx, gy, gz);
  }

  delay(2);
}
