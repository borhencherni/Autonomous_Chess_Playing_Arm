#include "step_dir_motor.h"

void step_dir_motor_init(StepDirMotor* motor, StepDirConfig* config) {
  motor->config = *config;
}

void step_dir_motor_begin(StepDirMotor* motor) {
  pinMode(motor->config.step_pin, OUTPUT);
  pinMode(motor->config.dir_pin, OUTPUT);
  pinMode(motor->config.en_pin, OUTPUT);

  digitalWrite(motor->config.step_pin, LOW);
  digitalWrite(motor->config.dir_pin, LOW);
  step_dir_motor_set_enabled(motor, true);
}

void step_dir_motor_set_enabled(StepDirMotor* motor, bool enabled) {
  bool level = motor->config.en_active_low ? !enabled : enabled;
  digitalWrite(motor->config.en_pin, level ? HIGH : LOW);
}

void step_dir_motor_set_direction(StepDirMotor* motor, bool positive_direction) {
  digitalWrite(motor->config.dir_pin, positive_direction ? HIGH : LOW);
}

void step_dir_motor_step_once(StepDirMotor* motor) {
  digitalWrite(motor->config.step_pin, HIGH);
  delayMicroseconds(motor->config.pulse_us);
  digitalWrite(motor->config.step_pin, LOW);
}

void step_dir_motor_move_steps(StepDirMotor* motor, int32_t steps, uint32_t step_period_us) {
  if (steps == 0) {
    return;
  }

  bool positive = steps > 0;
  uint32_t count = static_cast<uint32_t>(positive ? steps : -steps);
  step_dir_motor_set_direction(motor, positive);

  uint32_t safe_period = (step_period_us <= motor->config.pulse_us) ? motor->config.pulse_us + 2 : step_period_us;
  uint32_t low_time = safe_period - motor->config.pulse_us;

  for (uint32_t i = 0; i < count; ++i) {
    step_dir_motor_step_once(motor);
    delayMicroseconds(low_time);
  }
}
