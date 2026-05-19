#include "inverse_kinematics.h"

#include <math.h>

#define K_RAD_TO_DEG 57.2957795f

static float clampf(float v, float lo, float hi) {
  if (v < lo) {
    return lo;
  }
  if (v > hi) {
    return hi;
  }
  return v;
}

void inverse_kinematics_init(InverseKinematics* ik,
                             float link1_mm,
                             float link2_mm,
                             float steps_per_deg_base,
                             float steps_per_deg_shoulder,
                             float steps_per_deg_elbow,
                             float steps_per_deg_wrist,
                             float steps_per_deg_gripper) {
  ik->link1_mm = link1_mm;
  ik->link2_mm = link2_mm;
  ik->spd_base = steps_per_deg_base;
  ik->spd_shoulder = steps_per_deg_shoulder;
  ik->spd_elbow = steps_per_deg_elbow;
  ik->spd_wrist = steps_per_deg_wrist;
  ik->spd_gripper = steps_per_deg_gripper;
}

bool inverse_kinematics_solve(InverseKinematics* ik, CartesianTarget* target, JointSteps* out_steps) {
  float r = sqrtf(target->x_mm * target->x_mm + target->y_mm * target->y_mm);
  float z = target->z_mm;
  float d = sqrtf(r * r + z * z);

  if (d > (ik->link1_mm + ik->link2_mm) || d < fabsf(ik->link1_mm - ik->link2_mm)) {
    return false;
  }

  float base_rad = atan2f(target->y_mm, target->x_mm);

  float cos_elbow = clampf((r * r + z * z - ik->link1_mm * ik->link1_mm - ik->link2_mm * ik->link2_mm) /
                               (2.0f * ik->link1_mm * ik->link2_mm),
                           -1.0f, 1.0f);
  float elbow_rad = acosf(cos_elbow);

  float phi = atan2f(z, r);
  float psi = atan2f(ik->link2_mm * sinf(elbow_rad), ik->link1_mm + ik->link2_mm * cosf(elbow_rad));
  float shoulder_rad = phi - psi;

  float base_deg = base_rad * K_RAD_TO_DEG;
  float shoulder_deg = shoulder_rad * K_RAD_TO_DEG;
  float elbow_deg = elbow_rad * K_RAD_TO_DEG;

  out_steps->base = static_cast<int32_t>(base_deg * ik->spd_base);
  out_steps->shoulder = static_cast<int32_t>(shoulder_deg * ik->spd_shoulder);
  out_steps->elbow = static_cast<int32_t>(elbow_deg * ik->spd_elbow);
  out_steps->wrist = static_cast<int32_t>(target->wrist_deg * ik->spd_wrist);
  out_steps->gripper = static_cast<int32_t>(target->gripper_deg * ik->spd_gripper);
  return true;
}
