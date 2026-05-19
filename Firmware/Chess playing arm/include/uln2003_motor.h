#pragma once

#include <Arduino.h>

struct Uln2003Motor {
  uint8_t pins[4];
  uint8_t phase_index = 0;
};

void uln2003_motor_init(Uln2003Motor* motor, uint8_t in1, uint8_t in2, uint8_t in3, uint8_t in4);
void uln2003_motor_begin(Uln2003Motor* motor);
void uln2003_motor_release(Uln2003Motor* motor);
void uln2003_motor_move_steps(Uln2003Motor* motor, int32_t steps, uint32_t step_period_us);
