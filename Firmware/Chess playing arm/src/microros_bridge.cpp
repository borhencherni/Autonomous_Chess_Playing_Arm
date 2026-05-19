#include "microros_bridge.h"

static String readLineNonBlocking() {
  static String buffer;
  while (Serial.available() > 0) {
    char c = static_cast<char>(Serial.read());
    if (c == '\n') {
      String line = buffer;
      buffer = "";
      line.trim();
      return line;
    }
    buffer += c;
  }
  return "";
}

static void microros_bridge_parse_line(MicroRosBridge* bridge, String line) {
  if (line.startsWith("POSE,")) {
    MotionCommand cmd;
    cmd.valid = true;
    cmd.is_cartesian = true;

    int commas[6] = {-1, -1, -1, -1, -1, -1};
    int found = 0;
    for (int i = 0; i < line.length() && found < 6; ++i) {
      if (line[i] == ',') {
        commas[found++] = i;
      }
    }
    if (found == 5) {
      cmd.x_mm = line.substring(commas[0] + 1, commas[1]).toFloat();
      cmd.y_mm = line.substring(commas[1] + 1, commas[2]).toFloat();
      cmd.z_mm = line.substring(commas[2] + 1, commas[3]).toFloat();
      cmd.wrist_deg = line.substring(commas[3] + 1, commas[4]).toFloat();
      cmd.gripper_deg = line.substring(commas[4] + 1).toFloat();
      bridge->pending_command = cmd;
    }
  } else if (line.startsWith("JOG,")) {
    MotionCommand cmd;
    cmd.valid = true;
    cmd.is_joint_jog = true;

    int commas[6] = {-1, -1, -1, -1, -1, -1};
    int found = 0;
    for (int i = 0; i < line.length() && found < 6; ++i) {
      if (line[i] == ',') {
        commas[found++] = i;
      }
    }
    if (found == 5) {
      cmd.jog_steps[0] = line.substring(commas[0] + 1, commas[1]).toInt();
      cmd.jog_steps[1] = line.substring(commas[1] + 1, commas[2]).toInt();
      cmd.jog_steps[2] = line.substring(commas[2] + 1, commas[3]).toInt();
      cmd.jog_steps[3] = line.substring(commas[3] + 1, commas[4]).toInt();
      cmd.jog_steps[4] = line.substring(commas[4] + 1).toInt();
      bridge->pending_command = cmd;
    }
  }
}

void microros_bridge_begin(MicroRosBridge* bridge) {
  Serial.begin(115200);
  bridge->pending_command = MotionCommand{};
}

void microros_bridge_spin_once(MicroRosBridge* bridge) {
  String line = readLineNonBlocking();
  if (!line.isEmpty()) {
    microros_bridge_parse_line(bridge, line);
  }
}

bool microros_bridge_has_command(MicroRosBridge* bridge) {
  return bridge->pending_command.valid;
}

MotionCommand microros_bridge_pop_command(MicroRosBridge* bridge) {
  MotionCommand cmd = bridge->pending_command;
  bridge->pending_command = MotionCommand{};
  return cmd;
}

void microros_bridge_publish_status(RobotStatus* status) {
  Serial.print("STATUS,");
  Serial.print(status->encoder_deg, 2);
  Serial.print(',');
  for (int i = 0; i < 5; ++i) {
    Serial.print(status->joints_steps[i]);
    if (i < 4) {
      Serial.print(',');
    }
  }
  Serial.println();
}
