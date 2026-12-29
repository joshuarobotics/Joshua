#include <Arduino.h>
#include <EEPROM.h>

#include "joshua_stepdir_device.h"
#include "transport_serial.h"

namespace {
constexpr uint32_t kBootMagic = 0x4A574249u;
constexpr int kBootCounterOffset = 0;

struct BootRecord {
  uint32_t magic;
  uint32_t counter;
};

SerialTransport serial;
frame_transport_t transport;
uint8_t response[JW_MAX_FRAME_LEN];
size_t pending_response_length;

void TransmitTimeout(void*) {
  StepDirDeviceFault();
}

bool ValidOutputPin(uint8_t pin) {
  // Pins 0 and 1 carry UART0 (JoshuaWire) on Arduino Uno.
  return pin < NUM_DIGITAL_PINS && pin != 0 && pin != 1;
}

uint32_t BootId() {
  // Reserves EEPROM bytes 0..7 for a persistent non-zero boot counter.
  BootRecord record{};
  EEPROM.get(kBootCounterOffset, record);
  if (record.magic != kBootMagic) {
    record.magic = kBootMagic;
    record.counter = 1;
  } else {
    ++record.counter;
    if (record.counter == 0) record.counter = 1;
  }
  EEPROM.put(kBootCounterOffset, record);
  return record.counter;
}
}  // namespace

void setup() {
  StepDirDeviceInit(BootId(), "uno-stepdir", ValidOutputPin);
  transport = TransportSerialInit(&serial, {115200, 20});
  serial_frame_transport_set_tx_timeout(
      &serial, JW_SERIAL_TX_STOP_TIMEOUT_MS, TransmitTimeout, nullptr);
  pending_response_length = 0;
}

void loop() {
  StepDirDeviceService();
  if (pending_response_length == 0) {
    uint8_t request[JW_MAX_FRAME_LEN];
    size_t size = 0;
    if (transport.poll_receive(transport.context, request, sizeof(request), &size) == FRAME_OK) {
      const int result = StepDirDeviceProcess(request, size, response, sizeof(response));
      if (result > 0) pending_response_length = static_cast<size_t>(result);
    }
  }
  if (pending_response_length &&
      transport.try_send(transport.context, response, pending_response_length) == FRAME_OK)
    pending_response_length = 0;
}
