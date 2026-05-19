#pragma once

#include <Arduino.h>

struct MotionCommand {
  bool valid = false;
  bool is_cartesian = false;
  bool is_joint_jog = false;
  float x_mm = 0.0f;
  float y_mm = 0.0f;
  float z_mm = 0.0f;
  float wrist_deg = 0.0f;
  float gripper_deg = 0.0f;
  int32_t jog_steps[5] = {0, 0, 0, 0, 0};
};

struct RobotStatus {
  float encoder_deg = 0.0f;
  int32_t joints_steps[5] = {0, 0, 0, 0, 0};
};

struct MicroRosBridge {
  MotionCommand pending_command;
};

void microros_bridge_begin(MicroRosBridge* bridge);
void microros_bridge_spin_once(MicroRosBridge* bridge);
bool microros_bridge_has_command(MicroRosBridge* bridge);
MotionCommand microros_bridge_pop_command(MicroRosBridge* bridge);
void microros_bridge_publish_status(RobotStatus* status);
