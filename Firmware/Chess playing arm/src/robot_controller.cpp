#include "robot_controller.h"

#define K_STEP_PERIOD_FAST_US 600
#define K_STATUS_PERIOD_MS 100

void robot_controller_init(RobotController* controller,
                           StepDirMotor* m1,
                           StepDirMotor* m2,
                           StepDirMotor* m3,
                           StepDirMotor* m4,
                           Uln2003Motor* m5,
                           AS5600Encoder* encoder,
                           InverseKinematics* ik,
                           MicroRosBridge* bridge) {
  controller->m1 = m1;
  controller->m2 = m2;
  controller->m3 = m3;
  controller->m4 = m4;
  controller->m5 = m5;
  controller->encoder = encoder;
  controller->ik = ik;
  controller->bridge = bridge;
  controller->joints_steps[0] = 0;
  controller->joints_steps[1] = 0;
  controller->joints_steps[2] = 0;
  controller->joints_steps[3] = 0;
  controller->joints_steps[4] = 0;
  controller->last_status_ms = 0;
}

void robot_controller_begin(RobotController* controller) {
  step_dir_motor_begin(controller->m1);
  step_dir_motor_begin(controller->m2);
  step_dir_motor_begin(controller->m3);
  step_dir_motor_begin(controller->m4);
  uln2003_motor_begin(controller->m5);
}

static RobotStatus robot_controller_make_status(RobotController* controller) {
  RobotStatus status;
  status.encoder_deg = as5600_encoder_read_angle_degrees(controller->encoder);
  for (int i = 0; i < 5; ++i) {
    status.joints_steps[i] = controller->joints_steps[i];
  }
  return status;
}

static void robot_controller_execute_joint_move(RobotController* controller, JointSteps* target_delta_steps) {
  step_dir_motor_move_steps(controller->m1, target_delta_steps->base, kStepPeriodFastUs);
  step_dir_motor_move_steps(controller->m2, target_delta_steps->shoulder, kStepPeriodFastUs);
  step_dir_motor_move_steps(controller->m3, target_delta_steps->elbow, kStepPeriodFastUs);
  step_dir_motor_move_steps(controller->m4, target_delta_steps->wrist, kStepPeriodFastUs);
  uln2003_motor_move_steps(controller->m5, target_delta_steps->gripper, kStepPeriodFastUs);

  controller->joints_steps[0] += target_delta_steps->base;
  controller->joints_steps[1] += target_delta_steps->shoulder;
  controller->joints_steps[2] += target_delta_steps->elbow;
  controller->joints_steps[3] += target_delta_steps->wrist;
  controller->joints_steps[4] += target_delta_steps->gripper;
}

void robot_controller_update(RobotController* controller) {
  microros_bridge_spin_once(controller->bridge);

  if (microros_bridge_has_command(controller->bridge)) {
    MotionCommand cmd = microros_bridge_pop_command(controller->bridge);

    if (cmd.is_joint_jog) {
      JointSteps jog{};
      jog.base = cmd.jog_steps[0];
      jog.shoulder = cmd.jog_steps[1];
      jog.elbow = cmd.jog_steps[2];
      jog.wrist = cmd.jog_steps[3];
      jog.gripper = cmd.jog_steps[4];
      robot_controller_execute_joint_move(controller, &jog);
    } else if (cmd.is_cartesian) {
      JointSteps absolute_target{};
      CartesianTarget target{
          cmd.x_mm,
          cmd.y_mm,
          cmd.z_mm,
          cmd.wrist_deg,
          cmd.gripper_deg,
      };

      if (inverse_kinematics_solve(controller->ik, &target, &absolute_target)) {
        JointSteps delta{};
        delta.base = absolute_target.base - controller->joints_steps[0];
        delta.shoulder = absolute_target.shoulder - controller->joints_steps[1];
        delta.elbow = absolute_target.elbow - controller->joints_steps[2];
        delta.wrist = absolute_target.wrist - controller->joints_steps[3];
        delta.gripper = absolute_target.gripper - controller->joints_steps[4];
        robot_controller_execute_joint_move(controller, &delta);
      }
    }
  }

  uint32_t now = millis();
  if (now - controller->last_status_ms >= K_STATUS_PERIOD_MS) {
    controller->last_status_ms = now;
    RobotStatus status = robot_controller_make_status(controller);
    microros_bridge_publish_status(&status);
  }
}
