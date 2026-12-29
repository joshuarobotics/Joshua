#pragma once

#include "robot/board/joshua_wire/joshua_wire_board.h"
#include "robot/board/proto/board.pb.h"

namespace robot::board {

class ArduinoBoard : public JoshuaWireBoard {
 public:
  ArduinoBoard() : JoshuaWireBoard(robot::board::BoardType::ARDUINO_UNO) {}
};

}  // namespace robot::board
