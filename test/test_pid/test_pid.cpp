// Unit tests for the PID controller. They run on your PC, no ESP32 needed:
//
//   pio test -e native
#include <unity.h>

#include "pid.h"

static PID pid;

// Time helper: tests step the controller every 20 ms, like the firmware.
static const uint32_t STEP_US = 20000;
static const float    STEP_S  = 0.02f;

void setUp() {}
void tearDown() {}

// With all gains at zero the controller is "off" and must output nothing,
// whatever the error is. The firmware ships like this (feed-forward only).
static void test_zero_gains_output_zero() {
  pid_init(&pid, 0.0f, 0.0f, 0.0f, 100.0f);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, pid_step(&pid, 1.0f, 0.0f, 1 * STEP_US));
  TEST_ASSERT_EQUAL_FLOAT(0.0f, pid_step(&pid, 1.0f, 0.0f, 2 * STEP_US));
}

// The first call has no previous timestamp, so dt is unknown: output 0.
static void test_first_step_returns_zero() {
  pid_init(&pid, 10.0f, 0.0f, 0.0f, 100.0f);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, pid_step(&pid, 1.0f, 0.0f, 1 * STEP_US));
}

// P only: output = Kp * error.
static void test_proportional() {
  pid_init(&pid, 10.0f, 0.0f, 0.0f, 100.0f);
  pid_step(&pid, 1.0f, 0.0f, 1 * STEP_US);
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 10.0f, pid_step(&pid, 1.0f, 0.0f, 2 * STEP_US));
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, -5.0f, pid_step(&pid, 0.0f, 0.5f, 3 * STEP_US));
}

// I only: a constant error makes the output ramp by Ki * error * dt each step.
static void test_integral_accumulates() {
  pid_init(&pid, 0.0f, 5.0f, 0.0f, 100.0f);
  pid_step(&pid, 1.0f, 0.0f, 1 * STEP_US);
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 5.0f * 1 * STEP_S, pid_step(&pid, 1.0f, 0.0f, 2 * STEP_US));
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 5.0f * 2 * STEP_S, pid_step(&pid, 1.0f, 0.0f, 3 * STEP_US));
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 5.0f * 3 * STEP_S, pid_step(&pid, 1.0f, 0.0f, 4 * STEP_US));
}

// Anti-windup: however long the error lasts, the I term never exceeds
// i_term_max, and it recovers quickly once the error changes sign.
static void test_integral_is_clamped() {
  const float i_term_max = 2.0f;
  pid_init(&pid, 0.0f, 5.0f, 0.0f, i_term_max);
  float out = 0.0f;
  for (uint32_t i = 1; i <= 1000; i++) out = pid_step(&pid, 10.0f, 0.0f, i * STEP_US);
  TEST_ASSERT_FLOAT_WITHIN(1e-3f, i_term_max, out);
  for (uint32_t i = 1001; i <= 2000; i++) out = pid_step(&pid, -10.0f, 0.0f, i * STEP_US);
  TEST_ASSERT_FLOAT_WITHIN(1e-3f, -i_term_max, out);
}

// D only: output = Kd * (change in error) / dt.
static void test_derivative() {
  pid_init(&pid, 0.0f, 0.0f, 0.5f, 100.0f);
  pid_step(&pid, 0.0f, 0.0f, 1 * STEP_US);  // error 0
  // Error jumps from 0 to 1 in one step.
  TEST_ASSERT_FLOAT_WITHIN(1e-3f, 0.5f * 1.0f / STEP_S, pid_step(&pid, 1.0f, 0.0f, 2 * STEP_US));
  // Error stays at 1: no change, no D output.
  TEST_ASSERT_FLOAT_WITHIN(1e-3f, 0.0f, pid_step(&pid, 1.0f, 0.0f, 3 * STEP_US));
}

// A long stall (dt > 0.5 s) must not produce a huge I or D kick.
static void test_long_gap_is_ignored() {
  pid_init(&pid, 10.0f, 5.0f, 0.5f, 100.0f);
  pid_step(&pid, 1.0f, 0.0f, 1 * STEP_US);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, pid_step(&pid, 1.0f, 0.0f, 1 * STEP_US + 2000000));
}

// pid_reset clears the accumulated integral.
static void test_reset_clears_state() {
  pid_init(&pid, 0.0f, 5.0f, 0.0f, 100.0f);
  for (uint32_t i = 1; i <= 50; i++) pid_step(&pid, 1.0f, 0.0f, i * STEP_US);
  pid_reset(&pid);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, pid.integral);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, pid_step(&pid, 1.0f, 0.0f, 51 * STEP_US));
}

// Changing gains live (the /pid_gains topic) can reset the state so the old
// integral does not jolt the motors.
static void test_set_gains() {
  pid_init(&pid, 0.0f, 5.0f, 0.0f, 100.0f);
  for (uint32_t i = 1; i <= 50; i++) pid_step(&pid, 1.0f, 0.0f, i * STEP_US);
  pid_set_gains(&pid, 1.0f, 2.0f, 3.0f, /*reset_state=*/true);
  TEST_ASSERT_EQUAL_FLOAT(1.0f, pid.kp);
  TEST_ASSERT_EQUAL_FLOAT(2.0f, pid.ki);
  TEST_ASSERT_EQUAL_FLOAT(3.0f, pid.kd);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, pid.integral);
}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_zero_gains_output_zero);
  RUN_TEST(test_first_step_returns_zero);
  RUN_TEST(test_proportional);
  RUN_TEST(test_integral_accumulates);
  RUN_TEST(test_integral_is_clamped);
  RUN_TEST(test_derivative);
  RUN_TEST(test_long_gap_is_ignored);
  RUN_TEST(test_reset_clears_state);
  RUN_TEST(test_set_gains);
  return UNITY_END();
}
