#include <BluetoothSerial.h>
#include <Arduino.h>
#include <math.h>
#include <algorithm>
#include <HardwareSerial.h>
#include <strings.h>

HardwareSerial myport(0);

// 引脚定义
const int LED_pin = 7;
const int car_pin1 = 5;
const int car_pin2 = 20;
const int car_pin3 = 19;
const int car_pin4 = 22;

// PWM通道定义
const int pwm_channel_L1 = 0;
const int pwm_channel_L2 = 1;
const int pwm_channel_R1 = 2;
const int pwm_channel_R2 = 3;

bool hasValidPositionData = false;
unsigned long lastDataTime = 0;
const unsigned long DATA_TIMEOUT = 1000;
const unsigned long REJECT_HOLD_MS = 180;
const unsigned long NAV_WAIT_REPORT_INTERVAL = 400;
const unsigned long BAD_LINE_REPORT_INTERVAL = 400;
const float XY_STEP_REJECT_DIST = 0.28f;
const float XY_ABS_REJECT_LIMIT = 1.80f;
unsigned long lastNavWaitReportTime = 0;
unsigned long lastBadLineReportTime = 0;
unsigned long lastAcceptedPoseTime = 0;

// 小车参数
float car_speed = 100;
float LR_Speed_Gain = 1;

// 导航参数
float Destination[3] = {0.0f, 0.0f, 0.0f};
float Target_Yaw = 1.55f;
float Position[3] = {0.0f, 0.0f, 0.0f};
float Yaw = 0.0f;
float LastAcceptedPosition[3] = {0.0f, 0.0f, 0.0f};
float LastAcceptedYaw = 0.0f;
bool hasAcceptedPose = false;
float delta;

// 控制参数
const float Step_Interval = 100;
const float Angle_Interval = 30;
const float Distance_Tolerance = 0.10f;
const float Angle_Tolerance = 0.2f;
const float Yaw_Tolerance = 0.2f;

enum OperationMode {
  MODE_NAVIGATION,
  MODE_BLUETOOTH
};
OperationMode currentMode = MODE_NAVIGATION;

enum Moving_Stage {
  ORIENT,
  GO_STRAIGHT,
  YAW_ADJUST,
  STOP
};
Moving_Stage Stage = ORIENT;

BluetoothSerial SerialBT;

void copyPose(const float src[3], float dst[3]) {
  for (int i = 0; i < 3; ++i) {
    dst[i] = src[i];
  }
}

void maybeReportWaitingForPose() {
  unsigned long now = millis();
  if (now - lastNavWaitReportTime >= NAV_WAIT_REPORT_INTERVAL) {
    SerialBT.println("等待有效定位数据...");
    lastNavWaitReportTime = now;
  }
}

void maybeReportBadLine(const String &line) {
  unsigned long now = millis();
  if (now - lastBadLineReportTime >= BAD_LINE_REPORT_INTERVAL) {
    SerialBT.print("未知数据或格式错误: ");
    SerialBT.println(line);
    lastBadLineReportTime = now;
  }
}

void publishPose() {
  SerialBT.print('(');
  SerialBT.print(Position[0]);
  SerialBT.print(',');
  SerialBT.print(Position[1]);
  SerialBT.print(',');
  SerialBT.print(Position[2]);
  SerialBT.println(')');
  SerialBT.println(Yaw);
}

float planarDistanceXY(const float poseA[3], const float poseB[3]) {
  float dx = poseA[0] - poseB[0];
  float dy = poseA[1] - poseB[1];
  return sqrt(dx * dx + dy * dy);
}

bool shouldRejectPose(const float pose[3]) {
  if (abs(pose[0]) > XY_ABS_REJECT_LIMIT || abs(pose[1]) > XY_ABS_REJECT_LIMIT) {
    return true;
  }

  if (hasAcceptedPose) {
    float step = planarDistanceXY(pose, LastAcceptedPosition);
    if (step > XY_STEP_REJECT_DIST) {
      return true;
    }
  }

  return false;
}

float Yaw_mapping(float yawInput) {
  float theta = -yawInput;
  if (abs(theta + 2.0f * PI) < abs(theta)) {
    theta += 2.0f * PI;
  } else if (abs(theta - 2.0f * PI) < abs(theta)) {
    theta -= 2.0f * PI;
  }
  return theta;
}

bool parseRawPose(const String &data, float parsedPosition[3], float &parsedYaw) {
  String content = data.substring(1, data.length() - 1);

  int comma1 = content.indexOf(',');
  int comma2 = content.indexOf(',', comma1 + 1);
  int comma3 = content.indexOf(',', comma2 + 1);
  if (comma1 < 0 || comma2 < 0 || comma3 < 0) {
    return false;
  }

  parsedPosition[0] = content.substring(0, comma1).toFloat();
  parsedPosition[1] = content.substring(comma1 + 1, comma2).toFloat();
  parsedPosition[2] = content.substring(comma2 + 1, comma3).toFloat();
  parsedYaw = Yaw_mapping(content.substring(comma3 + 1).toFloat());
  return true;
}

void setup() {
  pinMode(LED_pin, OUTPUT);
  pinMode(car_pin1, OUTPUT);
  pinMode(car_pin2, OUTPUT);
  pinMode(car_pin3, OUTPUT);
  pinMode(car_pin4, OUTPUT);

  ledcSetup(pwm_channel_L1, 5000, 8);
  ledcSetup(pwm_channel_L2, 5000, 8);
  ledcSetup(pwm_channel_R1, 5000, 8);
  ledcSetup(pwm_channel_R2, 5000, 8);

  ledcAttachPin(car_pin1, pwm_channel_L1);
  ledcAttachPin(car_pin2, pwm_channel_L2);
  ledcAttachPin(car_pin3, pwm_channel_R1);
  ledcAttachPin(car_pin4, pwm_channel_R2);

  myport.begin(115200, SERIAL_8N1, 1, 25);
  SerialBT.begin("ESP32-Navigator");

  delay(2000);
  myport.println("System Ready");
  hasValidPositionData = false;
  lastDataTime = 0;
  lastAcceptedPoseTime = 0;
}

void loop() {
  checkBluetooth();
  Update_Position();

  if (currentMode == MODE_NAVIGATION) {
    GoTo(Destination, Target_Yaw);
  }

  delay(10);
}

void checkBluetooth() {
  if (SerialBT.available()) {
    char cmd = SerialBT.read();
    myport.print("Received BT Command: ");
    myport.println(cmd);

    if (cmd == 'H') {
      currentMode = MODE_NAVIGATION;
      SerialBT.println("Switched to NAVIGATION mode");
      halt();
      Stage = ORIENT;
      return;
    }

    currentMode = MODE_BLUETOOTH;
    HandleBluetoothCommand(cmd);
  }
}

void HandleBluetoothCommand(char cmd) {
  digitalWrite(LED_pin, HIGH);

  switch (cmd) {
    case 'F':
      forward(car_speed);
      SerialBT.println("Moving FORWARD");
      break;
    case 'B':
      back(car_speed);
      SerialBT.println("Moving BACKWARD");
      break;
    case 'L':
      left(car_speed);
      SerialBT.println("Turning LEFT");
      break;
    case 'R':
      right(car_speed);
      SerialBT.println("Turning RIGHT");
      break;
    case 'S':
      halt();
      SerialBT.println("STOPPED");
      break;
    case '1':
      car_speed = min(100.0f, car_speed + 10.0f);
      SerialBT.print("Speed+: ");
      SerialBT.println(car_speed);
      break;
    case '2':
      car_speed = max(0.0f, car_speed - 10.0f);
      SerialBT.print("Speed-: ");
      SerialBT.println(car_speed);
      break;
    case '3':
      Destination[0] = 1.0f;
      Destination[1] = 1.0f;
      halt();
      currentMode = MODE_NAVIGATION;
      Stage = ORIENT;
      SerialBT.println("Destination updated, switching to NAVIGATION mode");
      break;
    case '4':
      Destination[0] = -1.0f;
      Destination[1] = 1.0f;
      halt();
      currentMode = MODE_NAVIGATION;
      Stage = ORIENT;
      SerialBT.println("Destination updated, switching to NAVIGATION mode");
      break;
    case '5':
      Destination[0] = -1.0f;
      Destination[1] = -1.0f;
      halt();
      currentMode = MODE_NAVIGATION;
      Stage = ORIENT;
      SerialBT.println("Destination updated, switching to NAVIGATION mode");
      break;
    case '6':
      Destination[0] = 1.0f;
      Destination[1] = -1.0f;
      halt();
      currentMode = MODE_NAVIGATION;
      Stage = ORIENT;
      SerialBT.println("Destination updated, switching to NAVIGATION mode");
      break;
    case '7':
      Destination[0] = 0.0f;
      Destination[1] = 0.0f;
      halt();
      currentMode = MODE_NAVIGATION;
      Stage = ORIENT;
      SerialBT.println("Destination updated, switching to NAVIGATION mode");
      break;
    default:
      SerialBT.println("Unknown command");
      break;
  }

  digitalWrite(LED_pin, LOW);
}

void Update_Position() {
  static String buffer = "";

  while (myport.available()) {
    char c = myport.read();

    if (c == '\n') {
      if (isSpecialCommand(buffer)) {
        handleSpecialCommand(buffer);
      } else if (isValidDataLine(buffer)) {
        processPositionData(buffer);
      } else {
        maybeReportBadLine(buffer);
      }
      buffer = "";
    } else if (c != '\r') {
      buffer += c;
    }
  }

  unsigned long now = millis();
  if (lastAcceptedPoseTime == 0 || now - lastAcceptedPoseTime > DATA_TIMEOUT) {
    hasValidPositionData = false;
  } else if (now - lastAcceptedPoseTime <= REJECT_HOLD_MS) {
    hasValidPositionData = true;
  }
}

bool isSpecialCommand(String &line) {
  line.trim();
  return (line == "A" || line == "B" || line == "C" || line == "D");
}

void handleSpecialCommand(const String &cmd) {
  SerialBT.print("收到特殊指令: ");
  SerialBT.println(cmd);

  if (cmd == "A") {
    SerialBT.println("执行A操作");
    Destination[0] = 0.8f;
    Destination[1] = 0.8f;
    halt();
    currentMode = MODE_NAVIGATION;
    Stage = ORIENT;
    SerialBT.println("Destination updated, switching to NAVIGATION mode");
  } else if (cmd == "B") {
    SerialBT.println("执行B操作");
    Destination[0] = -0.8f;
    Destination[1] = 0.8f;
    halt();
    currentMode = MODE_NAVIGATION;
    Stage = ORIENT;
    SerialBT.println("Destination updated, switching to NAVIGATION mode");
  } else if (cmd == "C") {
    SerialBT.println("执行C操作");
    Destination[0] = 0.8f;
    Destination[1] = -0.8f;
    halt();
    currentMode = MODE_NAVIGATION;
    Stage = ORIENT;
    SerialBT.println("Destination updated, switching to NAVIGATION mode");
  } else if (cmd == "D") {
    SerialBT.println("执行D操作");
    Destination[0] = -0.8f;
    Destination[1] = -0.8f;
    halt();
    currentMode = MODE_NAVIGATION;
    Stage = ORIENT;
    SerialBT.println("Destination updated, switching to NAVIGATION mode");
  }
}

bool isValidDataLine(const String &line) {
  if (!line.startsWith("(") || !line.endsWith(")")) {
    return false;
  }

  String content = line.substring(1, line.length() - 1);
  int commaCount = 0;
  for (int i = 0; i < content.length(); i++) {
    if (content[i] == ',') {
      commaCount++;
    }
  }
  if (commaCount != 3) {
    return false;
  }

  for (int i = 0; i < content.length(); i++) {
    char c = content[i];
    if (!(isdigit(c) || c == '.' || c == '-' || c == ' ' || c == ',')) {
      return false;
    }
  }

  return true;
}

void processPositionData(const String &data) {
  float parsedPosition[3] = {0.0f, 0.0f, 0.0f};
  float parsedYaw = 0.0f;
  if (!parseRawPose(data, parsedPosition, parsedYaw)) {
    return;
  }

  if (shouldRejectPose(parsedPosition)) {
    if (hasAcceptedPose && millis() - lastAcceptedPoseTime <= REJECT_HOLD_MS) {
      copyPose(LastAcceptedPosition, Position);
      Yaw = LastAcceptedYaw;
      hasValidPositionData = true;
      publishPose();
    }
    return;
  }

  copyPose(parsedPosition, Position);
  Yaw = parsedYaw;
  copyPose(Position, LastAcceptedPosition);
  LastAcceptedYaw = Yaw;
  hasAcceptedPose = true;
  hasValidPositionData = true;
  lastAcceptedPoseTime = millis();
  lastDataTime = lastAcceptedPoseTime;
  publishPose();
}

void GoTo(float destination[3], float targetYaw) {
  if (!hasValidPositionData) {
    halt();
    maybeReportWaitingForPose();
    return;
  }

  float Vector2Des[3], Target_Distance, Angle2Target;

  Vector2Des[0] = destination[0] - Position[0];
  Vector2Des[1] = destination[1] - Position[1];
  Target_Distance = sqrt(Vector2Des[0] * Vector2Des[0] + Vector2Des[1] * Vector2Des[1]);
  Angle2Target = atan2(Vector2Des[1], Vector2Des[0]);

  float angle_diff = Min_Angle_Diff(Yaw, Angle2Target);
  switch (Stage) {
    case ORIENT:
      if (abs(angle_diff) >= Angle_Tolerance) {
        if (angle_diff > 0) {
          left(car_speed);
        } else {
          right(car_speed);
        }
      } else {
        halt();
        Stage = GO_STRAIGHT;
      }
      break;

    case GO_STRAIGHT:
      if (Target_Distance < Distance_Tolerance) {
        Stage = YAW_ADJUST;
      } else {
        angle_diff = Min_Angle_Diff(Yaw, Angle2Target);
        if (abs(angle_diff) > Angle_Tolerance) {
          Stage = ORIENT;
        } else {
          forward(car_speed);
        }
      }
      break;

    case YAW_ADJUST:
      if (abs(Min_Angle_Diff(Yaw, targetYaw)) >= Yaw_Tolerance) {
        if (Min_Angle_Diff(Yaw, targetYaw) > 0) {
          left(car_speed);
        } else {
          right(car_speed);
        }
      } else {
        halt();
        Stage = STOP;
      }
      break;

    case STOP:
      halt();
      break;
  }
}

float Min_Angle_Diff(float angle, float angleTarget) {
  float diff = angleTarget - angle;
  while (diff > PI) diff -= 2.0f * PI;
  while (diff < -PI) diff += 2.0f * PI;
  return diff;
}

void left(float velocity) {
  int F_speed = int(1.55 * 0.4 * velocity);
  int T_speed = int(1.55 * 0.4 * velocity);
  ledcWrite(pwm_channel_R2, 0);
  ledcWrite(pwm_channel_R1, T_speed);
  ledcWrite(pwm_channel_L2, T_speed);
  ledcWrite(pwm_channel_L1, 0);
}

void right(float velocity) {
  int F_speed = int(1.55 * 0.4 * velocity);
  int T_speed = int(1.55 * 0.4 * velocity);
  ledcWrite(pwm_channel_R2, T_speed);
  ledcWrite(pwm_channel_R1, 0);
  ledcWrite(pwm_channel_L2, 0);
  ledcWrite(pwm_channel_L1, T_speed);
}

void back(float velocity) {
  int F_speed = int(2.55 * velocity);
  int T_speed = int(2.55 * velocity);

  ledcWrite(pwm_channel_R2, 0);
  ledcWrite(pwm_channel_R1, T_speed);
  ledcWrite(pwm_channel_L2, 0);
  ledcWrite(pwm_channel_L1, T_speed);
}

void forward(float velocity) {
  int F_speed = int(2.55 * velocity);
  int T_speed = int(2.55 * velocity);

  ledcWrite(pwm_channel_R2, T_speed);
  ledcWrite(pwm_channel_R1, 0);
  ledcWrite(pwm_channel_L2, T_speed);
  ledcWrite(pwm_channel_L1, 0);
}

void halt() {
  ledcWrite(pwm_channel_L1, 0);
  ledcWrite(pwm_channel_L2, 0);
  ledcWrite(pwm_channel_R1, 0);
  ledcWrite(pwm_channel_R2, 0);
}
