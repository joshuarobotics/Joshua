#pragma once
#include <stdint.h>
#include <cstring>

struct FakeEeprom {
  uint8_t data[1024]{};
  template <typename T>
  T& get(int idx, T& value) {
    std::memcpy(&value, data + idx, sizeof(T));
    return value;
  }
  template <typename T>
  const T& put(int idx, const T& value) {
    std::memcpy(data + idx, &value, sizeof(T));
    return value;
  }
};
inline FakeEeprom EEPROM;
