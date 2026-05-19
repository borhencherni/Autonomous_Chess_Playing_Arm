#pragma once

#include <Arduino.h>
#include <Wire.h>

struct AS5600Encoder {
  TwoWire* wire = NULL;
  uint8_t address = 0x36;
};

bool as5600_encoder_begin(AS5600Encoder* encoder, TwoWire* wire, uint8_t address = 0x36);
uint16_t as5600_encoder_read_raw_angle(AS5600Encoder* encoder);
float as5600_encoder_read_angle_degrees(AS5600Encoder* encoder);
