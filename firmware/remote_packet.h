#pragma once
#include <stdint.h>

namespace RemoteWire {
constexpr uint16_t Magic = 0x5552;
constexpr uint8_t Version = 1, Channel = 1;
constexpr uint8_t Button = 1, SensorOK = 2, Test = 4;
constexpr uint32_t PeriodMs = 20, LinkTimeoutMs = 200;

struct __attribute__((packed)) Packet {
  uint16_t magic;
  uint8_t version, flags;
  uint16_t seq;
  int16_t handPitch, handRoll;
};
constexpr bool validPacket(const Packet& packet, unsigned length) {
  return length == sizeof(Packet) && packet.magic == Magic && packet.version == Version;
}
static_assert(sizeof(Packet) == 10, "Remote packet wire size");
static_assert(validPacket({Magic, Version, 0, 0, 0, 0}, 10) &&
              !validPacket({0, Version, 0, 0, 0, 0}, 10) &&
              !validPacket({Magic, 2, 0, 0, 0, 0}, 10) &&
              !validPacket({Magic, Version, 0, 0, 0, 0}, 9), "Remote packet validation");
}
