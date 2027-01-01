// Robot side of the MARPY dongle link (see lib/marpy_link/marpy_link.h for the
// protocol). No WiFi network, no passwords, no micro-ROS agent.
//
// Set up once, then it just works:
//   - A brand-new robot is "unpaired". It hops over the WiFi channels asking
//     "does any dongle want me?" (PAIR_REQUEST). When you put the dongle in
//     pairing mode and hold the robot next to it, the dongle answers and the
//     robot remembers that dongle in flash, forever.
//   - A paired robot listens only to its own dongle. The dongle broadcasts a
//     short beacon five times a second. If the robot stops hearing it (the
//     dongle was unplugged, or moved to another channel) it brakes and hops
//     over the channels until it finds the beacon again.
//   - To move a robot to another dongle, just pair it with the new one while
//     the old one is out of reach.
#include "comms.h"

#include <Arduino.h>
#include <Preferences.h>

#include "marpy_link.h"
#include "marpy_radio.h"
#include "motors.h"

#define FW_VERSION_MAJOR 1
#define FW_VERSION_MINOR 1

static const uint32_t STATUS_INTERVAL_MS = 1000;
static const uint32_t LINK_LOST_MS       = 2000;  // no beacon for this long = search
static const uint32_t HOP_DWELL_MS       = 450;   // time per channel (2 beacon periods)
static const uint8_t  FIRST_CHANNEL      = 1;
static const uint8_t  LAST_CHANNEL       = 13;

// ---- State shared between the WiFi task (on_radio_rx) and loop() ----------
// The radio callback runs on a different FreeRTOS task than loop(), so
// anything both touch is guarded by this spinlock.
static portMUX_TYPE lock = portMUX_INITIALIZER_UNLOCKED;

static bool     paired          = false;
static uint8_t  dongle_addr[6]  = {0};
static uint32_t dongle_heard_ms = 0;      // last beacon or command from our dongle
static bool     dongle_heard    = false;
static int8_t   dongle_rssi     = 0;
static bool     asking_to_pair  = false;  // currently sending PAIR_REQUESTs
static uint8_t  beacon_channel  = 0;      // channel our dongle says it is on

static bool              cmd_vel_pending   = false;
static marpy_cmd_vel_t   cmd_vel_latest    = {};
static bool              pid_gains_pending = false;
static marpy_pid_gains_t pid_gains_latest  = {};

static bool    accept_pending    = false;  // a dongle accepted our PAIR_REQUEST
static uint8_t accept_addr[6]    = {0};
static uint8_t accept_channel    = 0;

// ---- loop()-only state -----------------------------------------------------
static Preferences prefs;                 // small key/value store in flash
static bool     linked          = false;  // we currently hear our dongle
static uint8_t  channel         = FIRST_CHANNEL;
static uint32_t hop_ms          = 0;
static uint32_t search_start_ms = 0;
static uint8_t  tx_seq          = 0;
static bool     imu_ok          = false;

// =================== Receive (WiFi task) ===================
static void on_radio_rx(const uint8_t src[6], int8_t rssi,
                        const uint8_t *data, size_t len) {
  const uint8_t  type        = data[2];
  const uint8_t *payload     = data + MARPY_RADIO_HEADER_LEN;
  const size_t   payload_len = len - MARPY_RADIO_HEADER_LEN;

  portENTER_CRITICAL(&lock);

  if (type == MARPY_MSG_PAIR_ACCEPT) {
    marpy_pair_accept_t accept;
    if (asking_to_pair && marpy_pair_accept_unpack(payload, payload_len, &accept)) {
      memcpy(accept_addr, src, 6);
      accept_channel = accept.channel;
      accept_pending = true;
    }
  } else if (paired && memcmp(src, dongle_addr, 6) == 0) {
    // Anything from our own dongle proves the link is alive.
    dongle_heard_ms = millis();
    dongle_heard    = true;
    dongle_rssi     = rssi;

    if (type == MARPY_MSG_BEACON && payload_len == sizeof(marpy_beacon_t)) {
      beacon_channel = ((const marpy_beacon_t *)payload)->channel;
    } else if (type == MARPY_MSG_CMD_VEL && payload_len == sizeof(marpy_cmd_vel_t)) {
      memcpy(&cmd_vel_latest, payload, sizeof(cmd_vel_latest));
      cmd_vel_pending = true;
    } else if (type == MARPY_MSG_PID_GAINS && payload_len == sizeof(marpy_pid_gains_t)) {
      memcpy(&pid_gains_latest, payload, sizeof(pid_gains_latest));
      pid_gains_pending = true;
    }
  }
  // Everything else (other robots, other people's dongles) is ignored.

  portEXIT_CRITICAL(&lock);
}

// =================== Transmit ==============================
static void broadcast(uint8_t type, const void *payload, size_t payload_len) {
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
  st.cmd_rssi_dbm = dongle_rssi;
  portEXIT_CRITICAL(&lock);
  if (imu_ok) st.flags |= MARPY_STATUS_FLAG_IMU_OK;
  st.flags |= MARPY_STATUS_FLAG_OWNED;
  broadcast(MARPY_MSG_STATUS, &st, sizeof(st));
}

static void send_pair_request() {
  marpy_pair_request_t req;
  req.device_kind = MARPY_DEVICE_ROBOT;
  req.fw_major    = FW_VERSION_MAJOR;
  req.fw_minor    = FW_VERSION_MINOR;
  broadcast(MARPY_MSG_PAIR_REQUEST, &req, sizeof(req));
}

// =================== Pairing + channel search ==============
static void set_asking_to_pair(bool asking) {
  portENTER_CRITICAL(&lock);
  asking_to_pair = asking;
  portEXIT_CRITICAL(&lock);
}

static void start_search() {
  linked          = false;
  portENTER_CRITICAL(&lock);
  beacon_channel  = 0;
  dongle_heard    = false;
  portEXIT_CRITICAL(&lock);
  search_start_ms = millis();
  hop_ms          = millis();
  set_asking_to_pair(!paired);
}

static void finish_pairing(const uint8_t addr[6], uint8_t new_channel) {
  portENTER_CRITICAL(&lock);
  memcpy(dongle_addr, addr, 6);
  paired          = true;
  asking_to_pair  = false;
  dongle_heard_ms = millis();
  dongle_heard    = true;
  portEXIT_CRITICAL(&lock);

  if (new_channel >= FIRST_CHANNEL && new_channel <= LAST_CHANNEL) {
    channel = new_channel;
    marpy_radio_set_channel(channel);
  }
  prefs.putBytes("dongle", addr, 6);
  prefs.putUChar("channel", channel);
  Serial.printf("[Link] paired with dongle %02X:%02X:%02X:%02X:%02X:%02X on channel %d\n",
                addr[0], addr[1], addr[2], addr[3], addr[4], addr[5], channel);
}

// Runs every loop pass: keeps track of whether we hear our dongle, and hops
// channels while we don't.
static void update_link() {
  bool have_accept, heard;
  uint8_t addr[6], new_channel, said_channel;
  uint32_t heard_ms;

  portENTER_CRITICAL(&lock);
  have_accept = accept_pending; accept_pending = false;
  memcpy(addr, accept_addr, 6); new_channel = accept_channel;
  heard = dongle_heard; heard_ms = dongle_heard_ms;
  said_channel = beacon_channel;
  portEXIT_CRITICAL(&lock);

  if (have_accept) finish_pairing(addr, new_channel);

  // A strong signal can leak into the neighbouring channels, so we may hear
  // the beacon while tuned one channel off. The beacon says which channel the
  // dongle is really on; go there.
  if (said_channel >= FIRST_CHANNEL && said_channel <= LAST_CHANNEL && said_channel != channel) {
    channel = said_channel;
    marpy_radio_set_channel(channel);
  }

  const uint32_t now = millis();
  const bool alive = paired && heard && (now - heard_ms) < LINK_LOST_MS;

  if (alive) {
    if (!linked) {
      linked = true;
      set_asking_to_pair(false);
      if (prefs.getUChar("channel", 0) != channel) prefs.putUChar("channel", channel);
      Serial.printf("[Link] dongle found on channel %d\n", channel);
    }
    return;
  }

  if (linked) {
    Serial.println("[Link] lost the dongle, searching...");
    start_search();
  }

  // A paired robot that has searched for a while also accepts a new dongle.
  if (paired && (now - search_start_ms) > MARPY_PAIR_RETRY_MS) set_asking_to_pair(true);

  if (now - hop_ms >= HOP_DWELL_MS) {
    hop_ms  = now;
    channel = (channel >= LAST_CHANNEL) ? FIRST_CHANNEL : channel + 1;
    marpy_radio_set_channel(channel);
    bool asking;
    portENTER_CRITICAL(&lock);
    asking = asking_to_pair;
    portEXIT_CRITICAL(&lock);
    if (asking) send_pair_request();
  }
}

// =================== Public API ============================
bool comms_setup() {
  prefs.begin("marpy", /*readOnly=*/false);
  if (prefs.getBytesLength("dongle") == 6) {
    prefs.getBytes("dongle", dongle_addr, 6);
    paired  = true;
    channel = prefs.getUChar("channel", FIRST_CHANNEL);
    if (channel < FIRST_CHANNEL || channel > LAST_CHANNEL) channel = FIRST_CHANNEL;
  }

  if (!marpy_radio_begin(on_radio_rx, channel)) {
    Serial.println("[Link] ESP-NOW init failed");
    return false;
  }

  uint8_t mac[6];
  marpy_radio_own_addr(mac);
  Serial.printf("[Link] robot id %02X%02X%02X (MAC %02X:%02X:%02X:%02X:%02X:%02X)\n",
                mac[3], mac[4], mac[5], mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
  if (paired) {
    Serial.printf("[Link] paired with dongle %02X:%02X:%02X:%02X:%02X:%02X, looking for it...\n",
                  dongle_addr[0], dongle_addr[1], dongle_addr[2],
                  dongle_addr[3], dongle_addr[4], dongle_addr[5]);
  } else {
    Serial.println("[Link] not paired yet: put the dongle in pairing mode and hold the robot next to it");
  }
  start_search();
  return true;
}

void comms_spin_some() {
  update_link();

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
  if (linked && millis() - last_status_ms >= STATUS_INTERVAL_MS) {
    last_status_ms = millis();
    send_status();
  }
}

void comms_set_imu_ok(bool ok) { imu_ok = ok; }

// Telemetry is only sent while we hear our dongle: there is no point filling
// the air while searching, and we may be on the wrong channel anyway.
void comms_publish_joint_state(double left_pos_rad,  double right_pos_rad,
                               double left_vel_radps, double right_vel_radps) {
  if (!linked) return;
  marpy_joint_state_t js;
  js.t_ms              = millis();
  js.position_rad[0]   = (float)left_pos_rad;
  js.position_rad[1]   = (float)right_pos_rad;
  js.velocity_radps[0] = (float)left_vel_radps;
  js.velocity_radps[1] = (float)right_vel_radps;
  broadcast(MARPY_MSG_JOINT_STATE, &js, sizeof(js));
}

void comms_publish_imu(float ax, float ay, float az,
                       float gx, float gy, float gz) {
  if (!linked) return;
  marpy_imu_t imu;
  imu.t_ms          = millis();
  imu.accel_mps2[0] = ax; imu.accel_mps2[1] = ay; imu.accel_mps2[2] = az;
  imu.gyro_radps[0] = gx; imu.gyro_radps[1] = gy; imu.gyro_radps[2] = gz;
  broadcast(MARPY_MSG_IMU, &imu, sizeof(imu));
}
