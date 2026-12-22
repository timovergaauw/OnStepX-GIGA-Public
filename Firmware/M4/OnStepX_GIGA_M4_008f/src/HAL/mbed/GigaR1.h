// GIGA 0.01: compile-only baseline, no motor timing support yet.
#pragma once
#if !defined(CORE_CM4)
  #error "GIGA 0.01: select Cortex-M4 target"
#endif
#define HAL_FRACTIONAL_SEC 100.0F
#define HAL_VCC 3.3F
#define HAL_MAXRATE_LOWER_LIMIT 60
#define HAL_PULSE_WIDTH 10000
#include <Wire.h>
#ifndef HAL_WIRE
  #define HAL_WIRE Wire
#endif
#ifndef HAL_WIRE_CLOCK
  #define HAL_WIRE_CLOCK 100000
#endif
#if NV_DRIVER == NV_DEFAULT
  #undef NV_DRIVER
  #define NV_DRIVER NV_24256
#endif
#define HAL_TEMP() (NAN)
#define HAL_RESET() NVIC_SystemReset()

// Arduino Mbed requires typed GPIO arguments; preserve binary output semantics.
#define digitalWriteF(pin,value) { ::digitalWrite((pin), (value) ? HIGH : LOW); }
#define HAL_GPIO_MODE_CAST(mode) static_cast<ArduinoPinMode>(mode)

// GIGA 0.03d: isolate Arduino GPIO calls from OnStepX headers.
void gigaNativePinMode(int pin, int mode);
#define HAL_NATIVE_PIN_MODE(pin,mode) gigaNativePinMode((pin), (mode))
