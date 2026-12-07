#pragma once
#include "../remote_packet.h"

constexpr int HandSda = 33, HandScl = 35, HandButton = 16;
constexpr bool DefaultTestMode = true;
constexpr bool REMOTE_SWAP_AXES = true;  // GY-521 在麵包板上旋轉 90°。
constexpr uint8_t REMOTE_CHANNEL = RemoteWire::Channel;
