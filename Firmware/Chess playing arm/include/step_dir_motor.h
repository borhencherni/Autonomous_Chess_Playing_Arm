#pragma once

#include <Arduino.h>

struct StepDirConfig {
  uint8_t step_pin;
  uint8_t dir_pin;
  uint8_t en_pin;
  bool en_active_low = true;
  uint32_t pulse_us = 5;
};

struct StepDirMotor {
  StepDirConfig config;
};

void step_dir_motor_init(StepDirMotor* motor, StepDirConfig* config);
void step_dir_motor_begin(StepDirMotor* motor);
void step_dir_motor_set_enabled(StepDirMotor* motor, bool enabled);
void step_dir_motor_set_direction(StepDirMotor* motor, bool positive_direction);
void step_dir_motor_step_once(StepDirMotor* motor);
void step_dir_motor_move_steps(StepDirMotor* motor, int32_t steps, uint32_t step_period_us);
