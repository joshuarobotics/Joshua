#pragma once

#include <cstdint>
#include <vector>

#include "robot/comm/testing/fake_caller_sized_message_transport.h"

namespace robot::board {

inline std::vector<uint8_t> MakeStatusResponse(uint8_t servo_id,
                                               uint8_t error,
                                               const std::vector<uint8_t>& params) {
  const uint8_t length = static_cast<uint8_t>(params.size() + 2);
  std::vector<uint8_t> frame_from_id = {servo_id, length, error};
  frame_from_id.insert(frame_from_id.end(), params.begin(), params.end());
  uint32_t sum = 0;
  for (uint8_t byte : frame_from_id) sum += byte;
  const uint8_t checksum = static_cast<uint8_t>(~sum & 0xFF);

  std::vector<uint8_t> response = {0xFF, 0xFF};
  response.insert(response.end(), frame_from_id.begin(), frame_from_id.end());
  response.push_back(checksum);
  return response;
}

class FakeFeetechBus : public comm::FakeCallerSizedMessageTransport {
 public:
  void Reply(uint8_t id, const std::vector<uint8_t>& data = {}) {
    QueueResponse(MakeStatusResponse(id, 0, data));
  }

  void Identify(uint8_t id, uint8_t return_level = 1) {
    Reply(id);
    Reply(id, {9, 3});
    Reply(id, {return_level});
  }

  void HoldPreflight(uint8_t id, uint16_t position) {
    Reply(id, {9, 3});
    Reply(id, {0});
    Reply(id, {0, 0, 255, 15});
    Reply(id, {0});
    Reply(id, {static_cast<uint8_t>(position), static_cast<uint8_t>(position >> 8), 0, 0});
  }

  void Hold(uint8_t id, uint16_t position, uint16_t speed, uint8_t return_level = 1) {
    HoldPreflight(id, position);
    const auto lo = static_cast<uint8_t>(position);
    const auto hi = static_cast<uint8_t>(position >> 8);
    if (return_level) Reply(id);
    Reply(id, {lo, hi, 0, 0, static_cast<uint8_t>(speed), static_cast<uint8_t>(speed >> 8)});
    Reply(id, {lo, hi, 0, 0});
    Reply(id, {1});
  }
};

}  // namespace robot::board
