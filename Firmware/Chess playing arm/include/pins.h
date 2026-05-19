#pragma once

#include <Arduino.h>

// Update these pin mappings to match your ESP32 wiring.
#define TB5650_M1_STEP 26
#define TB5650_M1_DIR 25
#define TB5650_M1_EN 33

#define TB5650_M2_STEP 27
#define TB5650_M2_DIR 14
#define TB5650_M2_EN 32

#define TB5650_M3_STEP 12
#define TB5650_M3_DIR 13
#define TB5650_M3_EN 15

#define DRV8825_M4_STEP 4
#define DRV8825_M4_DIR 16
#define DRV8825_M4_EN 17

#define ULN2003_IN1 18
#define ULN2003_IN2 19
#define ULN2003_IN3 21
#define ULN2003_IN4 22

#define I2C_SDA 23
#define I2C_SCL 5
