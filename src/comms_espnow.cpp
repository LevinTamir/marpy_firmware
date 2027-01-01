// Robot side of the MARPY dongle link (see lib/marpy_link/marpy_link.h for the
// protocol). No WiFi network, no passwords, no micro-ROS agent: the robot
// just broadcasts its sensor data and listens for commands.
//
// How pairing works (there is nothing to configure):
//   - Telemetry (/joint_states, /imu, status) is broadcast, so any dongle
//     nearby hears it. The PC picks which robot to listen to by MAC address.
//   - The first dongle that sends this robot a command becomes its "owner".
//     While the owner keeps talking (the PC sends a heartbeat several times a
//     second), commands from other dongles are ignored. That stops the robot
//     next to you in a classroom from driving yours.
//   - If the owner goes quiet for OWNER_TIMEOUT_MS the robot is free again.
#include "comms.h"

#include <Arduino.h>

#include "marpy_link.h"
#include "marpy_radio.h"
#include "motors.h"

#define FW_VERSION_MAJOR 1
#define FW_VERSION_MINOR 0

static const uint32_t OWNER_TIMEOUT_MS   = 3000;
static const uint32_t STATUS_INTERVAL_MS = 1000;

// ---- State shared between the WiFi task (on_radio_rx) and loop() ----------
// The radio callback runs on a different FreeRTOS task than loop(), so
// anything both touch is guarded by this spinlock.
static portMUX_TYPE lock = portMUX_INITIALIZER_UNLOCKED;

static bool     has_owner         = false;
static uint8_t  owner_addr[6]     = {0};
static uint32_t owner_last_ms     = 0;
static int8_t   owner_rssi        = 0;

static bool              cmd_vel_pending   = false;
static marpy_cmd_vel_t   cmd_vel_latest    = {};
static bool              pid_gains_pending = false;
static marpy_pid_gains_t pid_gains_latest  = {};

static uint8_t tx_seq = 0;
static bool    imu_ok = false;

// =================== Receive (WiFi task) ===================
static void on_radio_rx(const uint8_t src[6], int8_t rssi,
                        const uint8_t *data, size_t len) {
  const uint8_t  type        = data[2];
  const uint8_t *payload     = data + MARPY_RADIO_HEADER_LEN;
  const size_t   payload_len = len - MARPY_RADIO_HEADER_LEN;

  // Only PC -> robot messages are interesting; ignore other robots' telemetry.
  if (type != MARPY_MSG_CMD_VEL && type != MARPY_MSG_PID_GAINS &&
      type != MARPY_MSG_HEARTBEAT) {
    return;
  }

  const uint32_t now = millis();
  portENTER_CRITICAL(&lock);

  if (has_owner && (now - owner_last_ms) > OWNER_TIMEOUT_MS) has_owner = false;
  if (!has_owner) {
    memcpy(owner_addr, src, 6);
    has_owner = true;
  } else if (memcmp(owner_addr, src, 6) != 0) {
    portEXIT_CRITICAL(&lock);
    return;                       // someone else's dongle
  }
  owner_last_ms = now;
  owner_rssi    = rssi;

  if (type == MARPY_MSG_CMD_VEL && payload_len == sizeof(marpy_cmd_vel_t)) {
    memcpy(&cmd_vel_latest, payload, sizeof(cmd_vel_latest));
    cmd_vel_pending = true;
  } else if (type == MARPY_MSG_PID_GAINS && payload_len == sizeof(marpy_pid_gains_t)) {
    memcpy(&pid_gains_latest, payload, sizeof(pid_gains_latest));
    pid_gains_pending = true;
  }

  portEXIT_CRITICAL(&lock);
}

// =================== Transmit ==============================
static void send_telemetry(uint8_t type, const void *payload, size_t payload_len) {
  uint8_t packet[MARPY_RADIO_MAX_LEN];
  size_t n = marpy_radio_pack(packet, type, tx_seq++, payload, payload_len);
  if (n) marpy_radio_send(MARPY_BROADCAST_ADDR, packet, n);
}

static void send_status() {
  marpy_status_t st = {};
  st.uptime_ms = millis();
  st.fw_major  = FW_VERSION_MAJOR;
  st.fw_minor  = FW_VERSION_MINOR;

  portENTER_CRITICAL(&lock);
  if (has_owner && (millis() - owner_last_ms) > OWNER_TIMEOUT_MS) has_owner = false;
  const bool owned = has_owner;
  st.cmd_rssi_dbm  = owned ? owner_rssi : 0;
  portEXIT_CRITICAL(&lock);

  if (imu_ok) st.flags |= MARPY_STATUS_FLAG_IMU_OK;
  if (owned)  st.flags |= MARPY_STATUS_FLAG_OWNED;
  send_telemetry(MARPY_MSG_STATUS, &st, sizeof(st));
}

// =================== Public API ============================
bool comms_setup() {
  if (!marpy_radio_begin(on_radio_rx)) {
    Serial.println("[Link] ESP-NOW init failed");
    return false;
  }
  uint8_t mac[6];
  marpy_radio_own_addr(mac);
  Serial.printf("[Link] ESP-NOW ready on channel %d, robot id %02X%02X%02X "
                "(MAC %02X:%02X:%02X:%02X:%02X:%02X)\n",
                MARPY_LINK_CHANNEL, mac[3], mac[4], mac[5],
                mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
  return true;
}

void comms_spin_some() {
  // Take a snapshot of anything the radio callback left for us, then act on
  // it outside the critical section.
  bool have_cmd, have_gains;
  marpy_cmd_vel_t   cmd;
  marpy_pid_gains_t gains;

  portENTER_CRITICAL(&lock);
  have_cmd   = cmd_vel_pending;   cmd   = cmd_vel_latest;   cmd_vel_pending   = false;
  have_gains = pid_gains_pending; gains = pid_gains_latest; pid_gains_pending = false;
  portEXIT_CRITICAL(&lock);

  if (have_cmd) motors_apply_cmd_vel(cmd.linear_x, cmd.angular_z);
  if (have_gains) {
    motors_set_pid_gains(gains.kp, gains.ki, gains.kd);
    Serial.printf("[PID] gains updated: Kp=%.2f Ki=%.2f Kd=%.2f\n",
                  gains.kp, gains.ki, gains.kd);
  }

  static uint32_t last_status_ms = 0;
  if (millis() - last_status_ms >= STATUS_INTERVAL_MS) {
    last_status_ms = millis();
    send_status();
  }
}

void comms_set_imu_ok(bool ok) { imu_ok = ok; }

void comms_publish_joint_state(double left_pos_rad,  double right_pos_rad,
                               double left_vel_radps, double right_vel_radps) {
  marpy_joint_state_t js;
  js.t_ms              = millis();
  js.position_rad[0]   = (float)left_pos_rad;
  js.position_rad[1]   = (float)right_pos_rad;
  js.velocity_radps[0] = (float)left_vel_radps;
  js.velocity_radps[1] = (float)right_vel_radps;
  send_telemetry(MARPY_MSG_JOINT_STATE, &js, sizeof(js));
}

void comms_publish_imu(float ax, float ay, float az,
                       float gx, float gy, float gz) {
  marpy_imu_t imu;
  imu.t_ms          = millis();
  imu.accel_mps2[0] = ax; imu.accel_mps2[1] = ay; imu.accel_mps2[2] = az;
  imu.gyro_radps[0] = gx; imu.gyro_radps[1] = gy; imu.gyro_radps[2] = gz;
  send_telemetry(MARPY_MSG_IMU, &imu, sizeof(imu));
}
