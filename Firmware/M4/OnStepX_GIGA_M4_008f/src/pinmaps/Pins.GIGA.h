// GIGA EQ3 external Step/Dir motor drivers.
#pragma once
#define AXIS1_STEP_PIN 22
#define AXIS1_DIR_PIN 23
#define AXIS1_ENABLE_PIN 26
#define AXIS2_STEP_PIN 24
#define AXIS2_DIR_PIN 25
#define AXIS2_ENABLE_PIN 27
#if SERIAL_A_BAUD_DEFAULT != OFF
  #define SERIAL_A Serial1
#endif
