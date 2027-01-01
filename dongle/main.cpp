// MARPY USB dongle firmware.
//
// The dongle is a "radio to USB adapter": an ESP32 plugged into the PC that
// relays packets between the USB serial port and the robot's ESP-NOW radio.
//
//   PC (ROS 2 node marpy_dongle)  <--USB serial-->  dongle  <--ESP-NOW-->  robot
//
// It deliberately knows nothing about wheels or IMUs. Every MARPY radio packet
// from one of its own (paired) devices is forwarded to the PC together with
// the sender's MAC address, and every frame from the PC is sent to the
// address the PC names. The protocol lives in lib/marpy_link/marpy_link.h.
//
// The dongle also:
//   - remembers which robot and camera belong to it (pairing, stored in flash),
//   - broadcasts a beacon five times a second so its devices can find it,
//   - hosts a small hidden WiFi network that the camera joins to send its
//     video, and passes the JPEG frames on to the PC over USB.
//
// Build + flash:   pio run -e dongle_xiao_s3 -t upload  (Seeed XIAO ESP32-S3)
//                  pio run -e dongle_c3 -t upload       (ESP32-C3 SuperMini)
//                  pio run -e dongle_esp32 -t upload   (spare ESP32 dev board)
#include <Arduino.h>
#include <Preferences.h>

#include "marpy_link.h"
#include "marpy_radio.h"

#include <esp_system.h>
#if __has_include(<esp_mac.h>)
#include <esp_mac.h>   // where esp_read_mac lives in newer ESP-IDF versions
#endif

#define FW_VERSION_MAJOR 1
#define FW_VERSION_MINOR 1

// WiFi channel. By default each dongle picks 1, 6 or 11 from its own MAC
// address, so two kits in one room usually land on different channels and
// the choice never changes. Force one with -DMARPY_DONGLE_CHANNEL=11.
#ifndef MARPY_DONGLE_CHANNEL
#define MARPY_DONGLE_CHANNEL 0
#endif

// Status LED, set per board in platformio.ini. -1 disables it.
#ifndef MARPY_LED_PIN
#define MARPY_LED_PIN -1
#endif
#ifndef MARPY_LED_ACTIVE_LOW
#define MARPY_LED_ACTIVE_LOW 0
#endif

// =================== Identity + paired devices ===================
struct PairedDevice {
  uint8_t addr[6];
  uint8_t kind;      // MARPY_DEVICE_*
};

static Preferences  prefs;                       // small key/value store in flash
static uint8_t      own_addr[6];
static uint8_t      wifi_channel = 1;
static char         wifi_ssid[MARPY_SSID_MAX + 1];
static char         wifi_password[17];
static PairedDevice paired[MARPY_MAX_PAIRED];
static uint8_t      paired_count = 0;
static uint32_t     pairing_until_ms = 0;        // 0 = not in pairing mode
static uint8_t      tx_seq = 0;

static bool pairing_active() {
  if (pairing_until_ms && (int32_t)(millis() - pairing_until_ms) >= 0) pairing_until_ms = 0;
  return pairing_until_ms != 0;
}

static int find_paired(const uint8_t addr[6]) {
  for (int i = 0; i < paired_count; i++) {
    if (memcmp(paired[i].addr, addr, 6) == 0) return i;
  }
  return -1;
}

static void save_paired() {
  prefs.putBytes("paired", paired, paired_count * sizeof(PairedDevice));
  prefs.putUChar("count", paired_count);
}

static void remember_device(const uint8_t addr[6], uint8_t kind) {
  int i = find_paired(addr);
  if (i < 0) {
    if (paired_count == MARPY_MAX_PAIRED) {       // full: forget the oldest
      memmove(&paired[0], &paired[1], (MARPY_MAX_PAIRED - 1) * sizeof(PairedDevice));
      paired_count--;
    }
    i = paired_count++;
  }
  memcpy(paired[i].addr, addr, 6);
  paired[i].kind = kind;
  save_paired();
}

// Load (or on the very first boot, create) this dongle's settings.
static void load_identity() {
  prefs.begin("marpy", /*readOnly=*/false);
  esp_read_mac(own_addr, ESP_MAC_WIFI_STA);

  wifi_channel = MARPY_DONGLE_CHANNEL;
  if (wifi_channel < 1 || wifi_channel > 13) {
    static const uint8_t choices[3] = {1, 6, 11};  // the non-overlapping channels
    wifi_channel = choices[own_addr[5] % 3];
  }

  snprintf(wifi_ssid, sizeof(wifi_ssid), "marpy-%02X%02X%02X",
           own_addr[3], own_addr[4], own_addr[5]);

  // A random password, made once and kept. Only paired devices ever learn it.
  if (prefs.getString("password", wifi_password, sizeof(wifi_password)) != 16) {
    static const char alphabet[] = "abcdefghijkmnpqrstuvwxyz23456789";
    for (int i = 0; i < 16; i++) wifi_password[i] = alphabet[esp_random() % 32];
    wifi_password[16] = 0;
    prefs.putString("password", wifi_password);
  }

  paired_count = prefs.getUChar("count", 0);
  if (paired_count > MARPY_MAX_PAIRED ||
      prefs.getBytes("paired", paired, sizeof(paired)) != paired_count * sizeof(PairedDevice)) {
    paired_count = 0;
  }
}

// =================== Radio -> USB ===================
// Packets arrive on the WiFi task. Writing to Serial from there could block
// the radio, so the callback only drops them into a queue and loop() does
// the (slower) USB write.
struct RxItem {
  uint8_t src[6];
  int8_t  rssi;
  uint8_t len;
  uint8_t data[MARPY_RADIO_MAX_LEN];
};

static QueueHandle_t rx_queue      = nullptr;
static uint32_t      led_off_at_ms = 0;

static void on_radio_rx(const uint8_t src[6], int8_t rssi,
                        const uint8_t *data, size_t len) {
  RxItem item;
  memcpy(item.src, src, 6);
  item.rssi = rssi;
  item.len  = (uint8_t)len;
  memcpy(item.data, data, len);
  // If the queue is full (nobody on the PC is reading) the packet is dropped;
  // the PC notices from the gap in sequence numbers.
  xQueueSend(rx_queue, &item, 0);
}

static void led_set(bool on) {
#if MARPY_LED_PIN >= 0
  digitalWrite(MARPY_LED_PIN, (on ^ (MARPY_LED_ACTIVE_LOW != 0)) ? HIGH : LOW);
#else
  (void)on;
#endif
}

static void led_flash() {
  led_set(true);
  led_off_at_ms = millis() + 20;
}

static bool ensure_peer(const uint8_t addr[6]);

// A device nearby asked to be paired. Say yes only if the user put us in
// pairing mode and the device is close (strong signal), so we never grab a
// neighbour's robot. Signal strength 0 means "unknown": then we rely on
// pairing mode alone.
static void handle_pair_request(const RxItem &item) {
  if (!pairing_active()) return;
  if (item.len != MARPY_RADIO_HEADER_LEN + sizeof(marpy_pair_request_t)) return;
  if (item.rssi != 0 && item.rssi < MARPY_PAIR_MIN_RSSI) return;

  const uint8_t kind = item.data[MARPY_RADIO_HEADER_LEN];   // device_kind
  remember_device(item.src, kind);

  uint8_t bssid[6];
  WiFi.softAPmacAddress(bssid);
  uint8_t payload[MARPY_PAIR_ACCEPT_MAX_LEN];
  size_t payload_len = marpy_pair_accept_pack(payload, wifi_channel, bssid, wifi_ssid, wifi_password);
  uint8_t packet[MARPY_RADIO_MAX_LEN];
  size_t n = marpy_radio_pack(packet, MARPY_MSG_PAIR_ACCEPT, tx_seq++, payload, payload_len);
  if (n && ensure_peer(item.src)) marpy_radio_send(item.src, packet, n);

  // Tell the PC who joined.
  uint8_t frame[MARPY_SERIAL_MAX_ENCODED];
  n = marpy_serial_pack(frame, MARPY_MSG_PAIR_EVENT, 0, item.src, item.rssi, &kind, 1);
  if (n) Serial.write(frame, n);
}

static void forward_radio_to_usb() {
  RxItem item;
  uint8_t frame[MARPY_SERIAL_MAX_ENCODED];
  while (xQueueReceive(rx_queue, &item, 0) == pdTRUE) {
    if (item.data[2] == MARPY_MSG_PAIR_REQUEST) {
      handle_pair_request(item);
      continue;
    }
    if (find_paired(item.src) < 0) continue;      // not one of ours
    size_t n = marpy_serial_pack(frame, item.data[2], item.data[3], item.src, item.rssi,
                                 item.data + MARPY_RADIO_HEADER_LEN,
                                 item.len - MARPY_RADIO_HEADER_LEN);
    if (n) Serial.write(frame, n);
    led_flash();
  }
}

// =================== USB -> radio ===================
static void send_dongle_info(uint8_t seq) {
  marpy_dongle_info_t info;
  info.link_version = MARPY_LINK_VERSION;
  info.fw_major     = FW_VERSION_MAJOR;
  info.fw_minor     = FW_VERSION_MINOR;
  info.channel      = wifi_channel;
  info.paired_count = paired_count;

  uint8_t frame[MARPY_SERIAL_MAX_ENCODED];
  size_t n = marpy_serial_pack(frame, MARPY_MSG_DONGLE_INFO, seq, own_addr, 0, &info, sizeof(info));
  if (n) Serial.write(frame, n);
}

// The dongle talks to one robot at a time with unicast. ESP-NOW needs the
// destination registered as a "peer" first; we keep just the latest one.
static uint8_t unicast_peer[6] = {0};
static bool    have_unicast_peer = false;

static bool ensure_peer(const uint8_t addr[6]) {
  if (memcmp(addr, MARPY_BROADCAST_ADDR, 6) == 0) return true;   // added at startup
  if (have_unicast_peer && memcmp(addr, unicast_peer, 6) == 0) return true;
  if (have_unicast_peer) esp_now_del_peer(unicast_peer);
  have_unicast_peer = marpy_radio_add_peer(addr);
  if (have_unicast_peer) memcpy(unicast_peer, addr, 6);
  return have_unicast_peer;
}

static void handle_usb_frame(const uint8_t *enc, size_t enc_len) {
  uint8_t raw[MARPY_SERIAL_MAX_RAW];
  int payload_len = marpy_serial_unpack(enc, enc_len, raw);
  if (payload_len < 0) return;                    // corrupt frame: drop it

  const uint8_t  type    = raw[0];
  const uint8_t  seq     = raw[1];
  const uint8_t *addr    = raw + 2;
  const uint8_t *payload = raw + MARPY_SERIAL_HEADER_LEN;

  if (type >= MARPY_MSG_LOCAL_FIRST) {            // meant for the dongle itself
    if (type == MARPY_MSG_HELLO) {
      send_dongle_info(seq);
    } else if (type == MARPY_MSG_PAIR_START && payload_len == 1) {
      pairing_until_ms = payload[0] ? (millis() + payload[0] * 1000UL) | 1 : 0;
    } else if (type == MARPY_MSG_FORGET) {
      paired_count = 0;
      save_paired();
      send_dongle_info(seq);
    }
    return;
  }

  if (!ensure_peer(addr)) return;
  uint8_t packet[MARPY_RADIO_MAX_LEN];
  size_t n = marpy_radio_pack(packet, type, seq, payload, (size_t)payload_len);
  if (n) marpy_radio_send(addr, packet, n);
}

static void forward_usb_to_radio() {
  static uint8_t buf[MARPY_SERIAL_MAX_ENCODED];
  static size_t  len = 0;
  static bool    overflow = false;

  while (Serial.available() > 0) {
    uint8_t b = (uint8_t)Serial.read();
    if (b == 0x00) {                              // end-of-frame marker
      if (!overflow && len > 0) handle_usb_frame(buf, len);
      len = 0;
      overflow = false;
    } else if (len < sizeof(buf)) {
      buf[len++] = b;
    } else {
      overflow = true;                            // garbage; resync at next 0x00
    }
  }
}

// =================== Camera video: WiFi -> USB ===================
// The camera connects to us over TCP and sends frame after frame, each as a
// 4-byte length followed by that many JPEG bytes. We cut every frame into
// VIDEO_START / VIDEO_DATA... / VIDEO_END serial frames.
//
// Flow control comes for free: when the USB link is busy we simply stop
// reading from the TCP socket. TCP then holds the camera back, and the camera
// skips ahead to its newest picture, so the video stays live instead of
// lagging further and further behind.
static WiFiServer video_server(MARPY_VIDEO_TCP_PORT);
static WiFiClient video_client;
static uint32_t   video_remaining = 0;     // bytes of the current frame still to read
static uint16_t   video_frame_id  = 0;
static uint8_t    video_header[4];
static uint8_t    video_header_len = 0;

static void video_send(uint8_t type, const void *payload, size_t len) {
  uint8_t frame[MARPY_SERIAL_MAX_ENCODED];
  size_t n = marpy_serial_pack(frame, type, tx_seq++, own_addr, 0, payload, len);
  if (n) Serial.write(frame, n);
}

static void forward_video() {
  // A new connection replaces the old one: after a camera reboot the old
  // socket can look alive for a while, and the newest one is the real camera.
  if (video_server.hasClient() || !video_client || !video_client.connected()) {
    WiFiClient incoming = video_server.available();
    if (incoming) {
      if (video_client) video_client.stop();
      video_client     = incoming;
      video_client.setNoDelay(true);
      video_remaining  = 0;
      video_header_len = 0;
    }
    if (!video_client || !video_client.connected()) return;
  }

  // Send a few chunks per loop pass, and only while USB has room for them.
  for (int i = 0; i < 8; i++) {
    if (Serial.availableForWrite() < (int)MARPY_SERIAL_MAX_ENCODED) return;

    if (video_remaining == 0) {                // between frames: read the length
      while (video_header_len < 4 && video_client.available() > 0) {
        video_header[video_header_len++] = (uint8_t)video_client.read();
      }
      if (video_header_len < 4) return;
      video_header_len = 0;
      uint32_t length;
      memcpy(&length, video_header, 4);
      if (length == 0 || length > MARPY_VIDEO_MAX_FRAME) {
        video_client.stop();                   // not a sane stream: start over
        return;
      }
      marpy_video_start_t start;
      start.frame_id = ++video_frame_id;
      start.length   = length;
      video_send(MARPY_MSG_VIDEO_START, &start, sizeof(start));
      video_remaining = length;
      continue;
    }

    int available = video_client.available();
    if (available <= 0) return;
    uint8_t chunk[2 + MARPY_VIDEO_CHUNK];
    size_t want = min((uint32_t)MARPY_VIDEO_CHUNK, min(video_remaining, (uint32_t)available));
    int got = video_client.read(chunk + 2, want);
    if (got <= 0) return;
    memcpy(chunk, &video_frame_id, 2);
    video_send(MARPY_MSG_VIDEO_DATA, chunk, 2 + (size_t)got);
    video_remaining -= (uint32_t)got;
    if (video_remaining == 0) video_send(MARPY_MSG_VIDEO_END, &video_frame_id, 2);
  }
}

// =================== Arduino entry points ===================
void setup() {
  Serial.begin(MARPY_SERIAL_BAUD);
#if ARDUINO_USB_CDC_ON_BOOT
  // Native-USB boards: never block on writes when no PC program is reading.
  Serial.setTxTimeoutMs(0);
#endif

#if MARPY_LED_PIN >= 0
  pinMode(MARPY_LED_PIN, OUTPUT);
#endif
  led_set(false);

  load_identity();
  rx_queue = xQueueCreate(32, sizeof(RxItem));

  if (!rx_queue || !marpy_radio_begin_ap(on_radio_rx, wifi_channel, wifi_ssid, wifi_password)) {
    // Fast blink forever = radio failed to start.
    while (true) {
      led_set(true);  delay(100);
      led_set(false); delay(100);
    }
  }
  video_server.begin();
}

// "Here I am, on this channel": lets our devices find us after power-up.
static void send_beacon() {
  marpy_beacon_t beacon;
  beacon.flags   = pairing_active() ? MARPY_BEACON_FLAG_PAIRING : 0;
  beacon.channel = wifi_channel;
  uint8_t packet[MARPY_RADIO_MAX_LEN];
  size_t n = marpy_radio_pack(packet, MARPY_MSG_BEACON, tx_seq++, &beacon, sizeof(beacon));
  if (n) marpy_radio_send(MARPY_BROADCAST_ADDR, packet, n);
}

void loop() {
  forward_usb_to_radio();
  forward_radio_to_usb();
  forward_video();

  static uint32_t last_beacon_ms = 0;
  if (millis() - last_beacon_ms >= MARPY_BEACON_INTERVAL_MS) {
    last_beacon_ms = millis();
    send_beacon();
  }

  if (led_off_at_ms && (int32_t)(millis() - led_off_at_ms) >= 0) {
    led_set(false);
    led_off_at_ms = 0;
  }

  // Sleep a tick only when idle so a burst of packets is drained quickly.
  const bool video_waiting = video_client && video_client.available() > 0;
  if (Serial.available() == 0 && uxQueueMessagesWaiting(rx_queue) == 0 && !video_waiting) delay(1);
}
