#pragma once
#include "NvDeviceBase.h"
#include <string.h>
extern uint8_t gigaNvBytes[32768];
extern uint32_t gigaNvGeneration;
class NvDeviceGigaRam final : public NvDevice {
  uint8_t (&bytes)[32768] = gigaNvBytes;
public:
  bool init() override { return true; }
  uint32_t sizeBytes() const override { return sizeof(bytes); }
  Endurance endurance() const override { return Endurance::High; }
  IoStatus read(uint16_t a, void* d, uint16_t n) override {
    if ((uint32_t)a+n > sizeof(bytes)) return IoStatus::OutOfRange;
    if (n && !d) return IoStatus::IoError;
    if (n) memcpy(d, bytes+a, n); return IoStatus::Ok;
  }
  IoStatus write(uint16_t a, const void* s, uint16_t n) override {
    if ((uint32_t)a+n > sizeof(bytes)) return IoStatus::OutOfRange;
    if (n && !s) return IoStatus::IoError;
    if (n && memcmp(bytes+a,s,n)!=0) { memcpy(bytes+a,s,n); ++gigaNvGeneration; } return IoStatus::Ok;
  }
};
