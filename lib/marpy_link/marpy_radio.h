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

#if ESP_IDF_VERSION_MAJOR < 5
// ESP-IDF 4 does not tell the ESP-NOW callback how strong the signal was. As
// a workaround we also listen in "promiscuous" mode, which sees every frame
// with its signal strength just before ESP-NOW handles it, and remember the
// sender and strength of the latest ESP-NOW-style frame.
static uint8_t marpy_last_rx_mac_[6]  = {0};
static int8_t  marpy_last_rx_rssi_    = 0;

static void marpy_radio_sniff_(void *buf, wifi_promiscuous_pkt_type_t type) {
  if (type != WIFI_PKT_MGMT) return;
  const wifi_promiscuous_pkt_t *pkt = (const wifi_promiscuous_pkt_t *)buf;
  if (pkt->payload[0] != 0xD0) return;          // 0xD0 = "action" frame (ESP-NOW)
  memcpy(marpy_last_rx_mac_, pkt->payload + 10, 6);   // bytes 10..15 = sender
  marpy_last_rx_rssi_ = (int8_t)pkt->rx_ctrl.rssi;
}
#endif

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
  int8_t rssi = (memcmp(mac, marpy_last_rx_mac_, 6) == 0) ? marpy_last_rx_rssi_ : 0;
  marpy_radio_rx_cb_(mac, rssi, data, (size_t)len);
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

// Switch the radio to a WiFi channel (1..13).
static inline bool marpy_radio_set_channel(uint8_t channel) {
  return esp_wifi_set_channel(channel, WIFI_SECOND_CHAN_NONE) == ESP_OK;
}

// Shared tail of the two begin functions: start ESP-NOW and listen.
static inline bool marpy_radio_start_(marpy_radio_rx_cb_t cb) {
  marpy_radio_rx_cb_ = cb;
  WiFi.setSleep(false);      // modem sleep would make us miss packets
#if ESP_IDF_VERSION_MAJOR < 5
  wifi_promiscuous_filter_t filter = {};
  filter.filter_mask = WIFI_PROMIS_FILTER_MASK_MGMT;
  esp_wifi_set_promiscuous_filter(&filter);
  esp_wifi_set_promiscuous_rx_cb(marpy_radio_sniff_);
  esp_wifi_set_promiscuous(true);
#endif
  if (esp_now_init() != ESP_OK) return false;
  if (esp_now_register_recv_cb(marpy_radio_on_recv_) != ESP_OK) return false;
  return marpy_radio_add_peer(MARPY_BROADCAST_ADDR);
}

// Robot/camera side: bring up the radio on `channel` and start listening.
// No WiFi network is joined.
static inline bool marpy_radio_begin(marpy_radio_rx_cb_t cb, uint8_t channel) {
  WiFi.persistent(false);    // don't wear the flash with WiFi settings
  WiFi.mode(WIFI_STA);       // station mode, but we never join a network
  WiFi.disconnect();
  if (!marpy_radio_set_channel(channel)) return false;
  return marpy_radio_start_(cb);
}

// Dongle side: host a private, hidden WiFi network on `channel` (the camera
// joins it to send video) and run ESP-NOW next to it on the same channel.
static inline bool marpy_radio_begin_ap(marpy_radio_rx_cb_t cb, uint8_t channel,
                                        const char *ssid, const char *password) {
  WiFi.persistent(false);
  WiFi.mode(WIFI_AP_STA);
  if (!WiFi.softAP(ssid, password, channel, /*ssid_hidden=*/1, /*max_connection=*/4)) return false;
  return marpy_radio_start_(cb);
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
