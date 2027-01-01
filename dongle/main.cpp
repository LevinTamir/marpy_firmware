// MARPY USB dongle firmware.
//
// The dongle is a "radio to USB adapter": an ESP32 plugged into the PC that
// relays packets between the USB serial port and the robot's ESP-NOW radio.
//
//   PC (ROS 2 node marpy_dongle)  <--USB serial-->  dongle  <--ESP-NOW-->  robot
//
// It deliberately knows nothing about wheels or IMUs. Every valid MARPY radio
// packet it hears is forwarded to the PC together with the sender's MAC
// address, and every frame from the PC is sent to the address the PC names.
// The protocol lives in lib/marpy_link/marpy_link.h.
//
// Build + flash:   pio run -e dongle_xiao_s3 -t upload  (Seeed XIAO ESP32-S3)
//                  pio run -e dongle_c3 -t upload       (ESP32-C3 SuperMini)
//                  pio run -e dongle_esp32 -t upload   (spare ESP32 dev board)
#include <Arduino.h>

#include "marpy_link.h"
#include "marpy_radio.h"

#define FW_VERSION_MAJOR 1
#define FW_VERSION_MINOR 0

// Status LED, set per board in platformio.ini. -1 disables it.
#ifndef MARPY_LED_PIN
#define MARPY_LED_PIN -1
#endif
#ifndef MARPY_LED_ACTIVE_LOW
#define MARPY_LED_ACTIVE_LOW 0
#endif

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

static void forward_radio_to_usb() {
  RxItem item;
  uint8_t frame[MARPY_SERIAL_MAX_ENCODED];
  while (xQueueReceive(rx_queue, &item, 0) == pdTRUE) {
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
  info.channel      = MARPY_LINK_CHANNEL;

  uint8_t mac[6];
  marpy_radio_own_addr(mac);
  uint8_t frame[MARPY_SERIAL_MAX_ENCODED];
  size_t n = marpy_serial_pack(frame, MARPY_MSG_DONGLE_INFO, seq, mac, 0, &info, sizeof(info));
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
    if (type == MARPY_MSG_HELLO) send_dongle_info(seq);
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

  rx_queue = xQueueCreate(32, sizeof(RxItem));

  if (!rx_queue || !marpy_radio_begin(on_radio_rx)) {
    // Fast blink forever = radio failed to start.
    while (true) {
      led_set(true);  delay(100);
      led_set(false); delay(100);
    }
  }
}

void loop() {
  forward_usb_to_radio();
  forward_radio_to_usb();

  if (led_off_at_ms && (int32_t)(millis() - led_off_at_ms) >= 0) {
    led_set(false);
    led_off_at_ms = 0;
  }

  // Sleep a tick only when idle so a burst of packets is drained quickly.
  if (Serial.available() == 0 && uxQueueMessagesWaiting(rx_queue) == 0) delay(1);
}
