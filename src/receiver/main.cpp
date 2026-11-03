/*
  ESP-NOW receiver (ESP32-S3)
  Stub for now: prints this board's Wi-Fi MAC, which the controller needs to address its packets.
*/
#include <Arduino.h>
#include <WiFi.h>

void setup() {
  Serial.begin(115200);
  WiFi.mode(WIFI_STA);
}

void loop() {
  Serial.printf("receiver MAC: %s\n", WiFi.macAddress().c_str());
  delay(2000);
}
