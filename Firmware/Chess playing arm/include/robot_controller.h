#pragma once

#include <Arduino.h>

#include "as5600_encoder.h"
#include "inverse_kinematics.h"
#include "microros_bridge.h"
#include "step_dir_motor.h"
#include "uln2003_motor.h"

struct RobotController {
  StepDirMotor* m1;
  StepDirMotor* m2;
  StepDirMotor* m3;
  StepDirMotor* m4;
  Uln2003Motor* m5;
  AS5600Encoder* encoder;
  InverseKinematics* ik;
  MicroRosBridge* bridge;
  int32_t joints_steps[5] = {0, 0, 0, 0, 0};
  uint32_t last_status_ms = 0;
};

void robot_controller_init(RobotController* controller,
                           StepDirMotor* m1,
                           StepDirMotor* m2,
                           StepDirMotor* m3,
                           StepDirMotor* m4,
                           Uln2003Motor* m5,
                           AS5600Encoder* encoder,
                           InverseKinematics* ik,
                           MicroRosBridge* bridge);
void robot_controller_begin(RobotController* controller);
void robot_controller_update(RobotController* controller);
