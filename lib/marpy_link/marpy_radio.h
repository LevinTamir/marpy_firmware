// Thin wrapper around ESP-NOW shared by the robot and the dongle firmware.
// It hides the differences between ESP-IDF versions (the receive callback
// changed its signature in IDF 5) so the rest of the code doesn't care which
// Arduino core it is built with.
#pragma once

#include <Arduino.h>
#include <WiFi.h>
#include <esp_idf_version.h>
#include <esp_now.h>
#include <esp_wifi.h>

#include "marpy_link.h"

// Called from the WiFi task for every valid MARPY packet received. Keep it
// short: copy the data somewhere and return. `rssi` is 0 when unknown.
typedef void (*marpy_radio_rx_cb_t)(const uint8_t src[6], int8_t rssi,
                                    const uint8_t *data, size_t len);

static marpy_radio_rx_cb_t marpy_radio_rx_cb_ = nullptr;

#if ESP_IDF_VERSION_MAJOR >= 5
static void marpy_radio_on_recv_(const esp_now_recv_info_t *info,
                                 const uint8_t *data, int len) {
  if (!marpy_radio_rx_cb_ || len <= 0 || !marpy_radio_valid(data, (size_t)len)) return;
  int8_t rssi = info->rx_ctrl ? (int8_t)info->rx_ctrl->rssi : 0;
  marpy_radio_rx_cb_(info->src_addr, rssi, data, (size_t)len);
}
#else
static void marpy_radio_on_recv_(const uint8_t *mac, const uint8_t *data, int len) {
  if (!marpy_radio_rx_cb_ || len <= 0 || !marpy_radio_valid(data, (size_t)len)) return;
  marpy_radio_rx_cb_(mac, 0, data, (size_t)len);   // IDF 4 gives no RSSI here
}
#endif

// Register `addr` as an ESP-NOW peer (needed before sending to it).
// Harmless if it is already registered.
static inline bool marpy_radio_add_peer(const uint8_t addr[6]) {
  if (esp_now_is_peer_exist(addr)) return true;
  esp_now_peer_info_t peer = {};
  memcpy(peer.peer_addr, addr, 6);
  peer.channel = 0;          // 0 = "whatever channel the radio is on"
  peer.ifidx   = WIFI_IF_STA;
  peer.encrypt = false;
  return esp_now_add_peer(&peer) == ESP_OK;
}

// Bring up the radio on MARPY_LINK_CHANNEL and start listening.
static inline bool marpy_radio_begin(marpy_radio_rx_cb_t cb) {
  marpy_radio_rx_cb_ = cb;

  WiFi.persistent(false);    // don't wear the flash with WiFi settings
  WiFi.mode(WIFI_STA);       // station mode, but we never join a network
  WiFi.disconnect();
  WiFi.setSleep(false);      // modem sleep would make us miss packets

  if (esp_wifi_set_channel(MARPY_LINK_CHANNEL, WIFI_SECOND_CHAN_NONE) != ESP_OK) return false;
  if (esp_now_init() != ESP_OK) return false;
  if (esp_now_register_recv_cb(marpy_radio_on_recv_) != ESP_OK) return false;
  return marpy_radio_add_peer(MARPY_BROADCAST_ADDR);
}

// Send one radio packet. Unicast packets are acknowledged and retried by the
// WiFi hardware; broadcast packets are fire-and-forget.
static inline bool marpy_radio_send(const uint8_t dest[6], const uint8_t *data, size_t len) {
  return esp_now_send(dest, data, len) == ESP_OK;
}

// This device's own MAC address.
static inline void marpy_radio_own_addr(uint8_t out[6]) {
  esp_wifi_get_mac(WIFI_IF_STA, out);
}
