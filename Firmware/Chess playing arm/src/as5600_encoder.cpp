#include "as5600_encoder.h"

#define AS5600_ANGLE_H 0x0E
#define AS5600_ANGLE_L 0x0F
#define AS5600_COUNTS 4096.0f
#define FULL_ROTATION_DEG 360.0f

bool as5600_encoder_begin(AS5600Encoder* encoder, TwoWire* wire, uint8_t address) {
  encoder->wire = wire;
  encoder->address = address;

  encoder->wire->beginTransmission(address);
  return encoder->wire->endTransmission() == 0;
}

uint16_t as5600_encoder_read_raw_angle(AS5600Encoder* encoder) {
  if (encoder->wire == NULL) {
    return 0;
  }

  encoder->wire->beginTransmission(encoder->address);
  encoder->wire->write(AS5600_ANGLE_H);
  if (encoder->wire->endTransmission(false) != 0) {
    return 0;
  }

  if (encoder->wire->requestFrom(static_cast<int>(encoder->address), 2) != 2) {
    return 0;
  }

  uint8_t high = encoder->wire->read();
  uint8_t low = encoder->wire->read();
  return static_cast<uint16_t>((high << 8) | low) & 0x0FFF;
}

float as5600_encoder_read_angle_degrees(AS5600Encoder* encoder) {
  return (static_cast<float>(as5600_encoder_read_raw_angle(encoder)) * FULL_ROTATION_DEG) / AS5600_COUNTS;
}
