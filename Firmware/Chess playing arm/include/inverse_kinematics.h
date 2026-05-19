#pragma once

#include <Arduino.h>

struct CartesianTarget {
  float x_mm;
  float y_mm;
  float z_mm;
  float wrist_deg;
  float gripper_deg;
};

struct JointSteps {
  int32_t base;
  int32_t shoulder;
  int32_t elbow;
  int32_t wrist;
  int32_t gripper;
};

struct InverseKinematics {
  float link1_mm;
  float link2_mm;
  float spd_base;
  float spd_shoulder;
  float spd_elbow;
  float spd_wrist;
  float spd_gripper;
};

void inverse_kinematics_init(InverseKinematics* ik,
                             float link1_mm,
                             float link2_mm,
                             float steps_per_deg_base,
                             float steps_per_deg_shoulder,
                             float steps_per_deg_elbow,
                             float steps_per_deg_wrist,
                             float steps_per_deg_gripper);
bool inverse_kinematics_solve(InverseKinematics* ik, CartesianTarget* target, JointSteps* out_steps);
