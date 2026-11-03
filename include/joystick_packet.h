// Shared by controller (ESP32-C3) and receiver (ESP32-S3): what goes over ESP-NOW.
#pragma once
#include <stdint.h>

// Both boards must be on the same Wi-Fi channel for ESP-NOW to work.
constexpr uint8_t ESPNOW_CHANNEL = 1;

// Receiver (ESP32-S3) Wi-Fi STA MAC, as printed by the receiver firmware.
constexpr uint8_t RECEIVER_MAC[6] = {0x28, 0x84, 0x85, 0x65, 0x52, 0xB8};

struct __attribute__((packed)) JoystickPacket {
  uint32_t seq;      // increments every packet; gaps on the receiver = lost packets
  float    nx, ny;   // normalized stick, -1..1, deadzone applied
  uint8_t  pressed;  // 1 while the stick button is held
};
