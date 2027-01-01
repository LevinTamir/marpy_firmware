// MARPY Link: the tiny radio protocol spoken between the robot and the USB
// dongle. Shared by the robot firmware (src/comms_espnow.cpp) and the dongle
// firmware (dongle/main.cpp). The PC side mirrors it in Python:
//   MARPY/src/marpy_dongle/marpy_dongle/protocol.py
// If you change anything here, change it there too and bump
// MARPY_LINK_VERSION.
//
// The radio is ESP-NOW: Espressif's connection-less protocol that sends small
// packets (up to 250 bytes) straight from one ESP32 to another. No router, no
// WiFi password, no IP addresses.
//
// ---------------------------------------------------------------------------
// 1. Radio packet (the ESP-NOW payload)
// ---------------------------------------------------------------------------
//
//   byte 0   magic   'M' (0x4D)   lets us ignore other people's ESP-NOW traffic
//   byte 1   version MARPY_LINK_VERSION
//   byte 2   type    one of MARPY_MSG_*
//   byte 3   seq     counter, +1 per packet per sender (used to count losses)
//   byte 4.. payload one of the packed structs below, little-endian
//
// ---------------------------------------------------------------------------
// 2. Serial frame (dongle <-> PC over USB)
// ---------------------------------------------------------------------------
//
//   byte 0      type
//   byte 1      seq
//   byte 2..7   addr   MAC address. Dongle->PC: who sent the packet.
//                      PC->dongle: who to send it to (FF:FF:FF:FF:FF:FF = all).
//   byte 8      rssi   signal strength in dBm (int8). 0 = unknown. PC sends 0.
//   byte 9..    payload
//   last 2      CRC-16/CCITT-FALSE over everything before it, low byte first
//
// The whole frame is then COBS-encoded (so it contains no 0x00 byte) and a
// single 0x00 is appended as the end-of-frame marker. A receiver that joins
// mid-stream just waits for the next 0x00 and is in sync again.
//
// The dongle does not interpret radio message types. It forwards every valid
// MARPY packet in both directions. Only types >= 0x70 are "local": they are
// answered by the dongle itself and never go on air.
#pragma once

#include <stddef.h>
#include <stdint.h>
#include <string.h>

#define MARPY_LINK_MAGIC    0x4D
#define MARPY_LINK_VERSION  1

#define MARPY_RADIO_HEADER_LEN   4
#define MARPY_RADIO_MAX_LEN      250   // ESP-NOW v1 limit
#define MARPY_MAX_PAYLOAD        (MARPY_RADIO_MAX_LEN - MARPY_RADIO_HEADER_LEN)

#define MARPY_SERIAL_HEADER_LEN  9     // type + seq + addr[6] + rssi
#define MARPY_SERIAL_MAX_RAW     (MARPY_SERIAL_HEADER_LEN + MARPY_MAX_PAYLOAD + 2)
// COBS adds at most 1 byte per 254, plus the 0x00 terminator.
#define MARPY_SERIAL_MAX_ENCODED (MARPY_SERIAL_MAX_RAW + 2 + 1)

#define MARPY_SERIAL_BAUD        921600  // ignored by native-USB boards

// ------------------------------ message types ------------------------------
enum {
  // PC -> robot
  MARPY_MSG_CMD_VEL     = 0x01,  // marpy_cmd_vel_t
  MARPY_MSG_PID_GAINS   = 0x02,  // marpy_pid_gains_t
  MARPY_MSG_HEARTBEAT   = 0x03,  // no payload; "a PC is still listening"

  // robot -> PC
  MARPY_MSG_JOINT_STATE = 0x10,  // marpy_joint_state_t
  MARPY_MSG_IMU         = 0x11,  // marpy_imu_t
  MARPY_MSG_STATUS      = 0x12,  // marpy_status_t, sent once per second

  // Camera video, dongle -> PC over USB only.
  // The camera sends JPEG frames to the dongle over the dongle's private
  // WiFi network (TCP port MARPY_VIDEO_TCP_PORT, each frame as a 4-byte
  // little-endian length followed by the JPEG bytes). The dongle cuts each
  // frame into serial frames:
  MARPY_MSG_VIDEO_START = 0x30,  // marpy_video_start_t
  MARPY_MSG_VIDEO_DATA  = 0x31,  // uint16 frame_id, then up to MARPY_VIDEO_CHUNK JPEG bytes
  MARPY_MSG_VIDEO_END   = 0x32,  // uint16 frame_id

  // One-time pairing and finding the dongle's channel. See "Pairing" below.
  MARPY_MSG_PAIR_REQUEST = 0x40, // device -> all: marpy_pair_request_t
  MARPY_MSG_PAIR_ACCEPT  = 0x41, // dongle -> device: marpy_pair_accept_t
  MARPY_MSG_BEACON       = 0x42, // dongle -> all, 5 Hz: marpy_beacon_t

  // PC <-> dongle only (never transmitted over the radio)
  MARPY_MSG_LOCAL_FIRST = 0x70,
  MARPY_MSG_HELLO       = 0x70,  // PC asks "are you a MARPY dongle?"
  MARPY_MSG_DONGLE_INFO = 0x71,  // marpy_dongle_info_t; addr = dongle's MAC
  MARPY_MSG_PAIR_START  = 0x72,  // PC -> dongle: uint8 seconds to stay in pairing mode (0 = stop)
  MARPY_MSG_PAIR_EVENT  = 0x73,  // dongle -> PC: addr = newly paired device, payload = its kind
  MARPY_MSG_FORGET      = 0x74,  // PC -> dongle: forget every paired device
};

// ------------------------------ pairing ------------------------------------
// Goal: set up once, then robot, camera and dongle find each other on every
// power-up, anywhere, with nothing typed in.
//
//  1. An unpaired device hops over WiFi channels 1..13 and broadcasts
//     PAIR_REQUEST on each.
//  2. The dongle answers only while the PC has put it in pairing mode
//     (PAIR_START) and only if the request is at least MARPY_PAIR_MIN_RSSI
//     strong, i.e. the device is held close to the dongle. That keeps a
//     neighbour's robot from being paired by accident.
//  3. PAIR_ACCEPT (unicast) carries the dongle's WiFi channel and the name,
//     address and password of its private network (used by the camera). The
//     device stores what it needs and the dongle's MAC in flash.
//  4. From then on the device only follows its own dongle, and the dongle
//     only forwards packets from its own devices. The dongle broadcasts a
//     BEACON five times a second; a device that stops hearing it hops over
//     the channels until it finds it again.
//  5. A paired device that cannot find its dongle for MARPY_PAIR_RETRY_MS
//     starts sending PAIR_REQUEST again while it searches, which is how a
//     board is moved to another kit.
#define MARPY_DEVICE_ROBOT   1
#define MARPY_DEVICE_CAMERA  2

#define MARPY_PAIR_MIN_RSSI  (-50)    // dBm; raise the range by lowering this
#define MARPY_PAIR_RETRY_MS  10000
#define MARPY_BEACON_INTERVAL_MS 200
#define MARPY_MAX_PAIRED     8        // devices one dongle remembers
#define MARPY_VIDEO_TCP_PORT 5005     // on the dongle, at 192.168.4.1
#define MARPY_VIDEO_CHUNK    (MARPY_MAX_PAYLOAD - 2)   // JPEG bytes per VIDEO_DATA
#define MARPY_VIDEO_MAX_FRAME 100000  // bytes; larger "frames" mean a confused stream
#define MARPY_SSID_MAX       32
#define MARPY_PASSWORD_MAX   63

typedef struct __attribute__((packed)) {
  uint8_t device_kind;       // MARPY_DEVICE_*
  uint8_t fw_major, fw_minor;
} marpy_pair_request_t;

// Variable length: channel, bssid[6], ssid_len, ssid bytes, password_len,
// password bytes (no terminating zeros). Use the helpers below.
typedef struct {
  uint8_t channel;
  uint8_t bssid[6];          // MAC of the dongle's WiFi network (not its ESP-NOW MAC)
  char    ssid[MARPY_SSID_MAX + 1];          // zero-terminated after unpack
  char    password[MARPY_PASSWORD_MAX + 1];  // zero-terminated after unpack
} marpy_pair_accept_t;

#define MARPY_BEACON_FLAG_PAIRING 0x01   // dongle is in pairing mode

typedef struct __attribute__((packed)) {
  uint8_t flags;             // MARPY_BEACON_FLAG_*
  uint8_t channel;
} marpy_beacon_t;

typedef struct __attribute__((packed)) {
  uint16_t frame_id;         // counts up, wraps
  uint32_t length;           // JPEG size in bytes
} marpy_video_start_t;

// ------------------------------ payloads -----------------------------------
// All fields little-endian (ESP32 and x86/ARM PCs are little-endian, so the
// structs can be copied as-is). `packed` removes compiler padding so the
// byte layout is exactly what you see here.

typedef struct __attribute__((packed)) {
  float linear_x;    // m/s, forward positive
  float angular_z;   // rad/s, counter-clockwise positive
} marpy_cmd_vel_t;

typedef struct __attribute__((packed)) {
  float kp, ki, kd;
} marpy_pid_gains_t;

typedef struct __attribute__((packed)) {
  uint32_t t_ms;             // robot uptime when sampled
  float    position_rad[2];  // [left, right] wheel angle
  float    velocity_radps[2];// [left, right] wheel speed
} marpy_joint_state_t;

typedef struct __attribute__((packed)) {
  uint32_t t_ms;
  float    accel_mps2[3];    // x, y, z
  float    gyro_radps[3];    // x, y, z
} marpy_imu_t;

#define MARPY_STATUS_FLAG_IMU_OK  0x01
#define MARPY_STATUS_FLAG_OWNED   0x02   // a PC is currently driving this robot

typedef struct __attribute__((packed)) {
  uint32_t uptime_ms;
  uint8_t  fw_major, fw_minor;
  uint8_t  flags;            // MARPY_STATUS_FLAG_*
  int8_t   cmd_rssi_dbm;     // how well the robot hears the dongle, 0 = unknown
} marpy_status_t;

typedef struct __attribute__((packed)) {
  uint8_t link_version;      // MARPY_LINK_VERSION the dongle was built with
  uint8_t fw_major, fw_minor;
  uint8_t channel;           // WiFi channel in use
  uint8_t paired_count;      // how many devices this dongle has paired
} marpy_dongle_info_t;

static const uint8_t MARPY_BROADCAST_ADDR[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

// ------------------------------ helpers ------------------------------------

#define MARPY_PAIR_ACCEPT_MAX_LEN (9 + MARPY_SSID_MAX + MARPY_PASSWORD_MAX)

// Serialise a PAIR_ACCEPT payload into `out` (MARPY_PAIR_ACCEPT_MAX_LEN
// bytes). Returns its length, or 0 if a string is too long.
static inline size_t marpy_pair_accept_pack(uint8_t *out, uint8_t channel,
                                            const uint8_t bssid[6],
                                            const char *ssid, const char *password) {
  size_t ssid_len = strlen(ssid), pass_len = strlen(password);
  if (ssid_len > MARPY_SSID_MAX || pass_len > MARPY_PASSWORD_MAX) return 0;
  size_t n = 0;
  out[n++] = channel;
  memcpy(out + n, bssid, 6);           n += 6;
  out[n++] = (uint8_t)ssid_len;
  memcpy(out + n, ssid, ssid_len);     n += ssid_len;
  out[n++] = (uint8_t)pass_len;
  memcpy(out + n, password, pass_len); n += pass_len;
  return n;
}

// Parse a PAIR_ACCEPT payload. Returns false if it is malformed.
static inline bool marpy_pair_accept_unpack(const uint8_t *in, size_t len,
                                            marpy_pair_accept_t *out) {
  if (len < 9) return false;
  size_t n = 0;
  out->channel = in[n++];
  memcpy(out->bssid, in + n, 6); n += 6;
  size_t ssid_len = in[n++];
  if (ssid_len > MARPY_SSID_MAX || n + ssid_len + 1 > len) return false;
  memcpy(out->ssid, in + n, ssid_len); out->ssid[ssid_len] = 0; n += ssid_len;
  size_t pass_len = in[n++];
  if (pass_len > MARPY_PASSWORD_MAX || n + pass_len != len) return false;
  memcpy(out->password, in + n, pass_len); out->password[pass_len] = 0;
  return true;
}

// Fill a radio packet. Returns its total length, or 0 if the payload is too big.
static inline size_t marpy_radio_pack(uint8_t *out, uint8_t type, uint8_t seq,
                                      const void *payload, size_t payload_len) {
  if (payload_len > MARPY_MAX_PAYLOAD) return 0;
  out[0] = MARPY_LINK_MAGIC;
  out[1] = MARPY_LINK_VERSION;
  out[2] = type;
  out[3] = seq;
  if (payload_len) memcpy(out + MARPY_RADIO_HEADER_LEN, payload, payload_len);
  return MARPY_RADIO_HEADER_LEN + payload_len;
}

// True if `data` looks like a MARPY radio packet of a version we understand.
static inline bool marpy_radio_valid(const uint8_t *data, size_t len) {
  return len >= MARPY_RADIO_HEADER_LEN && len <= MARPY_RADIO_MAX_LEN &&
         data[0] == MARPY_LINK_MAGIC && data[1] == MARPY_LINK_VERSION;
}

// CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF). Same as Python's
// binascii.crc_hqx(data, 0xFFFF).
static inline uint16_t marpy_crc16(const uint8_t *data, size_t len) {
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < len; i++) {
    crc ^= (uint16_t)data[i] << 8;
    for (int b = 0; b < 8; b++) {
      crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
    }
  }
  return crc;
}

// COBS (Consistent Overhead Byte Stuffing): rewrites a buffer so it contains
// no zero bytes, at a cost of ~1 extra byte. `out` needs len + len/254 + 1
// bytes. Returns the encoded length (without the 0x00 terminator).
static inline size_t marpy_cobs_encode(const uint8_t *in, size_t len, uint8_t *out) {
  size_t read = 0, write = 1, code_pos = 0;
  uint8_t code = 1;
  while (read < len) {
    if (in[read] == 0) {
      out[code_pos] = code;
      code = 1;
      code_pos = write++;
      read++;
    } else {
      out[write++] = in[read++];
      if (++code == 0xFF) {
        out[code_pos] = code;
        code = 1;
        code_pos = write++;
      }
    }
  }
  out[code_pos] = code;
  return write;
}

// Inverse of marpy_cobs_encode. `in` must not include the 0x00 terminator.
// Returns the decoded length, or 0 if the input is malformed or would
// overflow `out_cap`.
static inline size_t marpy_cobs_decode(const uint8_t *in, size_t len,
                                       uint8_t *out, size_t out_cap) {
  size_t read = 0, write = 0;
  while (read < len) {
    uint8_t code = in[read++];
    if (code == 0) return 0;
    for (uint8_t i = 1; i < code; i++) {
      if (read >= len || write >= out_cap) return 0;
      out[write++] = in[read++];
    }
    if (code != 0xFF && read < len) {
      if (write >= out_cap) return 0;
      out[write++] = 0;
    }
  }
  return write;
}

// Build a complete serial frame (COBS-encoded, 0x00-terminated) into `out`,
// which must hold MARPY_SERIAL_MAX_ENCODED bytes. Returns the number of bytes
// to write to the serial port, or 0 if the payload is too big.
static inline size_t marpy_serial_pack(uint8_t *out, uint8_t type, uint8_t seq,
                                       const uint8_t addr[6], int8_t rssi,
                                       const void *payload, size_t payload_len) {
  if (payload_len > MARPY_MAX_PAYLOAD) return 0;
  uint8_t raw[MARPY_SERIAL_MAX_RAW];
  raw[0] = type;
  raw[1] = seq;
  memcpy(raw + 2, addr, 6);
  raw[8] = (uint8_t)rssi;
  if (payload_len) memcpy(raw + MARPY_SERIAL_HEADER_LEN, payload, payload_len);
  size_t n = MARPY_SERIAL_HEADER_LEN + payload_len;
  uint16_t crc = marpy_crc16(raw, n);
  raw[n++] = (uint8_t)(crc & 0xFF);
  raw[n++] = (uint8_t)(crc >> 8);
  size_t enc = marpy_cobs_encode(raw, n, out);
  out[enc++] = 0x00;
  return enc;
}

// Decode one serial frame (the bytes between two 0x00 markers) into `raw`,
// which must hold MARPY_SERIAL_MAX_RAW bytes. Returns the payload length
// (>= 0) on success or -1 if the frame is corrupt. On success the fields are
// at raw[0]=type, raw[1]=seq, raw+2=addr, raw[8]=rssi, raw+9=payload.
static inline int marpy_serial_unpack(const uint8_t *enc, size_t enc_len, uint8_t *raw) {
  size_t n = marpy_cobs_decode(enc, enc_len, raw, MARPY_SERIAL_MAX_RAW);
  if (n < MARPY_SERIAL_HEADER_LEN + 2) return -1;
  uint16_t want = (uint16_t)raw[n - 2] | ((uint16_t)raw[n - 1] << 8);
  if (marpy_crc16(raw, n - 2) != want) return -1;
  return (int)(n - 2 - MARPY_SERIAL_HEADER_LEN);
}
