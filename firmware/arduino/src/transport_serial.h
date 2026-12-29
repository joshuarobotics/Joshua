#pragma once

#include "serial_frame_transport.h"

using SerialTransport = serial_frame_transport_t;

struct SerialTransportConfig {
  unsigned long baud_rate;
  uint32_t byte_timeout_ms;
};
frame_transport_t TransportSerialInit(SerialTransport* state, const SerialTransportConfig& config);
