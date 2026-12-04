/*
  ESP-NOW receiver (ESP32-S3)
  Prints every JoystickPacket (include/joystick_packet.h) from the controller:
    from <mac> seq=<n> nx=<x> ny=<y> btn=<0|1> lost=<total>
  "lost" counts gaps in the sequence numbers. Warns if nothing arrives for a second.
*/
#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <esp_mac.h>
#include "joystick_packet.h"
#include "leg_servo_pins.h"

portMUX_TYPE   mux = portMUX_INITIALIZER_UNLOCKED;
JoystickPacket latest;
uint8_t        latestMac[6];
bool           fresh = false;
uint32_t       received = 0, lost = 0, lastRxAt = 0;

// Runs in the Wi-Fi task: copy the packet out and let loop() do the printing.
void onReceive(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
  if (len != sizeof(JoystickPacket)) return;
  JoystickPacket p;
  memcpy(&p, data, sizeof p);
  portENTER_CRITICAL(&mux);
  if (received > 0 && p.seq > latest.seq + 1) lost += p.seq - latest.seq - 1;
  latest = p;
  memcpy(latestMac, info->src_addr, 6);
  received++;
  lastRxAt = millis();
  fresh = true;
  portEXIT_CRITICAL(&mux);
}

void setup() {
  holdLegServoSignalsLow();  // first: powered servos must never see a floating signal pin
  Serial.begin(115200);
  WiFi.mode(WIFI_STA);
  esp_wifi_set_channel(ESPNOW_CHANNEL, WIFI_SECOND_CHAN_NONE);
  uint8_t mac[6];
  esp_read_mac(mac, ESP_MAC_WIFI_STA);  // WiFi.macAddress() reads 00:00:.. until the radio has fully started
  Serial.printf("receiver MAC: %02X:%02X:%02X:%02X:%02X:%02X, channel %d\n",
                mac[0], mac[1], mac[2], mac[3], mac[4], mac[5], ESPNOW_CHANNEL);
  if (esp_now_init() != ESP_OK) {
    Serial.println("ESP-NOW init failed");
    while (true) delay(1000);
  }
  esp_now_register_recv_cb(onReceive);
}

void loop() {
  JoystickPacket p;
  uint8_t mac[6];
  uint32_t lostNow, rxAt;
  bool got;
  portENTER_CRITICAL(&mux);
  got = fresh;
  fresh = false;
  p = latest;
  memcpy(mac, latestMac, 6);
  lostNow = lost;
  rxAt = lastRxAt;
  portEXIT_CRITICAL(&mux);

  if (got) {
    Serial.printf("from %02X:%02X:%02X:%02X:%02X:%02X seq=%lu nx=%+.2f ny=%+.2f btn=%u lost=%lu\n",
                  mac[0], mac[1], mac[2], mac[3], mac[4], mac[5],
                  (unsigned long)p.seq, p.nx, p.ny, p.pressed, (unsigned long)lostNow);
  }

  static uint32_t lastWarn = 0;
  if (millis() - rxAt > 1000 && millis() - lastWarn > 1000) {
    lastWarn = millis();
    Serial.println("no packets from controller");
  }
  delay(5);
}
