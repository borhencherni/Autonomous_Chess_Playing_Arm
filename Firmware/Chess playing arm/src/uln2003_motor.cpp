#include "uln2003_motor.h"

#define K_HALF_STEP_SEQUENCE_INITIALIZER { \
  {1, 0, 0, 0}, \
  {1, 1, 0, 0}, \
  {0, 1, 0, 0}, \
  {0, 1, 1, 0}, \
  {0, 0, 1, 0}, \
  {0, 0, 1, 1}, \
  {0, 0, 0, 1}, \
  {1, 0, 0, 1} \
}

uint8_t kHalfStepSequence[8][4] = K_HALF_STEP_SEQUENCE_INITIALIZER;

static void uln2003_apply_phase(Uln2003Motor* motor, uint8_t phase) {
  for (uint8_t i = 0; i < 4; ++i) {
    digitalWrite(motor->pins[i], kHalfStepSequence[phase][i] ? HIGH : LOW);
  }
}

void uln2003_motor_init(Uln2003Motor* motor, uint8_t in1, uint8_t in2, uint8_t in3, uint8_t in4) {
  motor->pins[0] = in1;
  motor->pins[1] = in2;
  motor->pins[2] = in3;
  motor->pins[3] = in4;
  motor->phase_index = 0;
}

void uln2003_motor_begin(Uln2003Motor* motor) {
  for (uint8_t pin : motor->pins) {
    pinMode(pin, OUTPUT);
    digitalWrite(pin, LOW);
  }
}

void uln2003_motor_release(Uln2003Motor* motor) {
  for (uint8_t pin : motor->pins) {
    digitalWrite(pin, LOW);
  }
}

void uln2003_motor_move_steps(Uln2003Motor* motor, int32_t steps, uint32_t step_period_us) {
  if (steps == 0) {
    return;
  }

  bool cw = steps > 0;
  uint32_t count = static_cast<uint32_t>(cw ? steps : -steps);

  for (uint32_t i = 0; i < count; ++i) {
    if (cw) {
      motor->phase_index = (motor->phase_index + 1) % 8;
    } else {
      motor->phase_index = (motor->phase_index + 7) % 8;
    }
    uln2003_apply_phase(motor, motor->phase_index);
    delayMicroseconds(step_period_us);
  }
}
