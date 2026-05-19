#include <Arduino.h>

#include <Wire.h>

#include "as5600_encoder.h"
#include "inverse_kinematics.h"
#include "microros_bridge.h"
#include "pins.h"
#include "robot_controller.h"
#include "step_dir_motor.h"
#include "uln2003_motor.h"

StepDirMotor motor1;
StepDirMotor motor2;
StepDirMotor motor3;
StepDirMotor motor4;

Uln2003Motor motor5;

AS5600Encoder encoder;
InverseKinematics ik;
MicroRosBridge bridge;
RobotController robot;

void setupRobotHardware() {
  StepDirConfig motor1_config = {TB5650_M1_STEP, TB5650_M1_DIR, TB5650_M1_EN, true, 5};
  StepDirConfig motor2_config = {TB5650_M2_STEP, TB5650_M2_DIR, TB5650_M2_EN, true, 5};
  StepDirConfig motor3_config = {TB5650_M3_STEP, TB5650_M3_DIR, TB5650_M3_EN, true, 5};
  StepDirConfig motor4_config = {DRV8825_M4_STEP, DRV8825_M4_DIR, DRV8825_M4_EN, true, 5};

  step_dir_motor_init(&motor1, &motor1_config);
  step_dir_motor_init(&motor2, &motor2_config);
  step_dir_motor_init(&motor3, &motor3_config);
  step_dir_motor_init(&motor4, &motor4_config);

  uln2003_motor_init(&motor5, ULN2003_IN1, ULN2003_IN2, ULN2003_IN3, ULN2003_IN4);
  as5600_encoder_begin(&encoder, &Wire, 0x36);
  inverse_kinematics_init(&ik,
                          160.0f,
                          140.0f,
                          20.0f,
                          25.0f,
                          25.0f,
                          10.0f,
                          8.0f);
  robot_controller_init(&robot, &motor1, &motor2, &motor3, &motor4, &motor5, &encoder, &ik, &bridge);
}

void setup() {
  Wire.begin(I2C_SDA, I2C_SCL);
  setupRobotHardware();
  microros_bridge_begin(&bridge);
  robot_controller_begin(&robot);

}

void loop() {
  robot_controller_update(&robot);
}

