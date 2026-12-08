#pragma once
#include <stdint.h>

namespace RemoteWire {
constexpr uint16_t Magic = 0x5552;
constexpr uint8_t LegacyVersion = 1, Version = 2, Channel = 1;
constexpr unsigned LegacyPacketSize = 10;
constexpr uint8_t Button = 1, SensorOK = 2, Test = 4;
constexpr uint32_t PeriodMs = 20, LinkTimeoutMs = 200;

struct SensorCounters {
  uint32_t dynamicHold, invalidRange, invalidI2c;
};

struct __attribute__((packed)) Packet {
  uint16_t magic;
  uint8_t version, flags;
  uint16_t seq;
  int16_t handPitch, handRoll;
  SensorCounters sensorCounters{};
};
constexpr bool validPacket(const Packet& packet, unsigned length) {
  return packet.magic == Magic &&
         ((length == sizeof(Packet) && packet.version == Version) ||
          (length == LegacyPacketSize && packet.version == LegacyVersion));
}
static_assert(sizeof(Packet) == 22, "Remote packet wire size");
static_assert(validPacket({Magic, LegacyVersion, 0, 0, 0, 0}, LegacyPacketSize) &&
              !validPacket({0, Version, 0, 0, 0, 0}, 10) &&
              validPacket({Magic, Version, 0, 0, 0, 0}, sizeof(Packet)) &&
              !validPacket({Magic, Version, 0, 0, 0, 0}, 10) &&
              !validPacket({Magic, Version, 0, 0, 0, 0}, 9), "Remote packet validation");
}
