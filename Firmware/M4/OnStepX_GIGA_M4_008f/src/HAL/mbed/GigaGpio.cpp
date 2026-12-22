#include <Arduino.h>

#if defined(CORE_CM4) && (defined(ARDUINO_GIGA) || (defined(ARDUINO_ARCH_MBED_GIGA) && defined(STM32H747xx)))
// Keep this translation unit independent of OnStepX headers.
void gigaNativePinMode(int pin, int mode) {
  pinMode(pin, mode);
}
#endif
