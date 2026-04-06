#include <BluetoothSerial.h>
#include <Arduino.h>
#include <math.h>
#include <algorithm>
#include <HardwareSerial.h>
#include <strings.h>

HardwareSerial myport(0);

// 引脚定义
const int LED_pin = 7;    // 状态指示灯
const int car_pin1 = 5;   // 左电机控制1 (PWM)
const int car_pin2 = 20;  // 左电机控制2 (PWM)
const int car_pin3 = 19;  // 右电机控制1 (PWM)
const int car_pin4 = 22;  // 右电机控制2 (PWM)

// PWM通道定义
const int pwm_channel_L1 = 0;
const int pwm_channel_L2 = 1;
const int pwm_channel_R1 = 2;
const int pwm_channel_R2 = 3;

char lastSpecialChar = '\0';  // 存储接收到的特殊字符

bool hasValidPositionData = false;             // 标记是否收到有效位置数据
unsigned long lastDataTime = 0;                // 记录最后一次收到有效滤波数据的时间
const unsigned long DATA_TIMEOUT = 1000;       // 数据超时时间(ms)

// 小车参数
float car_speed = 100;
float LR_Speed_Gain = 1;

// 导航参数
float Destination[3] = {0.0f, 0.0f, 0.0f};    // 目标位置
float Target_Yaw = 1.55f;                     // 目标朝向
float Position[3] = {0.0f, 0.0f, 0.0f};       // 当前滤波后位置
float Yaw = 0.0f;                             // 当前滤波后朝向
float delta;

// 原始与滤波定位状态
float RawPosition[3] = {0.0f, 0.0f, 0.0f};
float RawYaw = 0.0f;
float FilteredPosition[3] = {0.0f, 0.0f, 0.0f};
float FilteredYaw = 0.0f;

// 控制参数
const float Step_Interval = 100;
const float Angle_Interval = 30;
const float Distance_Tolerance = 0.10f;
const float Angle_Tolerance = 0.2f;
const float Yaw_Tolerance = 0.2f;

// 车端定位滤波参数
const float XY_BOUNDS_LIMIT = 1.20f;
const float XY_JUMP_REJECT_DIST = 0.30f;
const float REACQUIRE_ADJACENT_LIMIT = 0.15f;
const float FILTER_ALPHA_XY = 0.35f;
const float FILTER_ALPHA_Z = 0.20f;
const float FILTER_ALPHA_YAW = 0.30f;
const int REACQUIRE_REQUIRED_COUNT = 3;

float reacquirePositions[REACQUIRE_REQUIRED_COUNT][3];
float reacquireYaws[REACQUIRE_REQUIRED_COUNT];
int reacquireCount = 0;

// 工作模式
enum OperationMode {
  MODE_NAVIGATION,
  MODE_BLUETOOTH
};
OperationMode currentMode = MODE_NAVIGATION;

// 导航状态机
enum Moving_Stage {
  ORIENT,
  GO_STRAIGHT,
  YAW_ADJUST,
  STOP
};
Moving_Stage Stage = ORIENT;

enum PoseFilterState {
  FILTER_UNINITIALIZED,
  FILTER_TRACKING,
  FILTER_REACQUIRE
};
PoseFilterState poseFilterState = FILTER_UNINITIALIZED;

BluetoothSerial SerialBT;

#define ENABLE_FILTER_DEBUG 0

void debugFilterLog(const String &message) {
#if ENABLE_FILTER_DEBUG
  // 需要独立调试口时在这里接入，不输出到 SerialBT 以免污染旧协议
  (void)message;
#else
  (void)message;
#endif
}

void copyPose(const float src[3], float dst[3]) {
  for (int i = 0; i < 3; ++i) {
    dst[i] = src[i];
  }
}

void clearReacquireBuffer() {
  reacquireCount = 0;
}

void resetPoseFilter(PoseFilterState nextState) {
  poseFilterState = nextState;
  clearReacquireBuffer();
}

float wrapAnglePi(float angle) {
  while (angle > PI) {
    angle -= 2.0f * PI;
  }
  while (angle < -PI) {
    angle += 2.0f * PI;
  }
  return angle;
}

float lowPassAngle(float previous, float target, float alpha) {
  float deltaAngle = wrapAnglePi(target - previous);
  return wrapAnglePi(previous + alpha * deltaAngle);
}

float planarDistance(const float poseA[3], const float poseB[3]) {
  float dx = poseA[0] - poseB[0];
  float dy = poseA[1] - poseB[1];
  return sqrt(dx * dx + dy * dy);
}

bool isPoseInBounds(const float pose[3]) {
  return abs(pose[0]) <= XY_BOUNDS_LIMIT && abs(pose[1]) <= XY_BOUNDS_LIMIT;
}

void publishFilteredPose() {
  copyPose(FilteredPosition, Position);
  Yaw = FilteredYaw;

  SerialBT.print('(');
  SerialBT.print(Position[0]);
  SerialBT.print(',');
  SerialBT.print(Position[1]);
  SerialBT.print(',');
  SerialBT.print(Position[2]);
  SerialBT.println(')');
  SerialBT.println(Yaw);
}

void initializeFilteredPose(const float pose[3], float yaw) {
  copyPose(pose, FilteredPosition);
  FilteredYaw = wrapAnglePi(yaw);
  copyPose(FilteredPosition, Position);
  Yaw = FilteredYaw;
}

void applyFilteredPoseUpdate(const float rawPose[3], float rawYaw) {
  FilteredPosition[0] += FILTER_ALPHA_XY * (rawPose[0] - FilteredPosition[0]);
  FilteredPosition[1] += FILTER_ALPHA_XY * (rawPose[1] - FilteredPosition[1]);
  FilteredPosition[2] += FILTER_ALPHA_Z * (rawPose[2] - FilteredPosition[2]);
  FilteredYaw = lowPassAngle(FilteredYaw, rawYaw, FILTER_ALPHA_YAW);
  copyPose(FilteredPosition, Position);
  Yaw = FilteredYaw;
}

void appendReacquireSample(const float pose[3], float yaw) {
  if (reacquireCount >= REACQUIRE_REQUIRED_COUNT) {
    return;
  }

  copyPose(pose, reacquirePositions[reacquireCount]);
  reacquireYaws[reacquireCount] = wrapAnglePi(yaw);
  reacquireCount++;
}

bool initializeFromReacquireSamples() {
  if (reacquireCount < REACQUIRE_REQUIRED_COUNT) {
    return false;
  }

  float meanPose[3] = {0.0f, 0.0f, 0.0f};
  float yawCosSum = 0.0f;
  float yawSinSum = 0.0f;

  for (int i = 0; i < reacquireCount; ++i) {
    meanPose[0] += reacquirePositions[i][0];
    meanPose[1] += reacquirePositions[i][1];
    meanPose[2] += reacquirePositions[i][2];
    yawCosSum += cos(reacquireYaws[i]);
    yawSinSum += sin(reacquireYaws[i]);
  }

  float countScale = 1.0f / reacquireCount;
  meanPose[0] *= countScale;
  meanPose[1] *= countScale;
  meanPose[2] *= countScale;

  initializeFilteredPose(meanPose, atan2(yawSinSum, yawCosSum));
  resetPoseFilter(FILTER_TRACKING);
  debugFilterLog("Pose filter relocked");
  return true;
}

bool updatePoseFilter(const float rawPose[3], float rawYaw) {
  if (poseFilterState == FILTER_UNINITIALIZED) {
    resetPoseFilter(FILTER_REACQUIRE);
    hasValidPositionData = false;
  }

  if (poseFilterState == FILTER_TRACKING) {
    if (!isPoseInBounds(rawPose)) {
      resetPoseFilter(FILTER_REACQUIRE);
      hasValidPositionData = false;
      debugFilterLog("Out-of-bounds raw pose, entering reacquire");
      return false;
    }

    float jumpDistance = planarDistance(rawPose, FilteredPosition);
    if (jumpDistance > XY_JUMP_REJECT_DIST) {
      resetPoseFilter(FILTER_REACQUIRE);
      appendReacquireSample(rawPose, rawYaw);
      hasValidPositionData = false;
      debugFilterLog("Jump rejected, entering reacquire");
      return false;
    }

    applyFilteredPoseUpdate(rawPose, rawYaw);
    return true;
  }

  if (!isPoseInBounds(rawPose)) {
    resetPoseFilter(FILTER_REACQUIRE);
    hasValidPositionData = false;
    debugFilterLog("Reacquire cleared by out-of-bounds pose");
    return false;
  }

  if (reacquireCount > 0) {
    float adjacentDistance = planarDistance(rawPose, reacquirePositions[reacquireCount - 1]);
    if (adjacentDistance > REACQUIRE_ADJACENT_LIMIT) {
      resetPoseFilter(FILTER_REACQUIRE);
      appendReacquireSample(rawPose, rawYaw);
      hasValidPositionData = false;
      debugFilterLog("Reacquire window restarted");
      return false;
    }
  }

  appendReacquireSample(rawPose, rawYaw);
  return initializeFromReacquireSamples();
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
  resetPoseFilter(FILTER_UNINITIALIZED);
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
        SerialBT.print("未知数据或格式错误: ");
        SerialBT.println(buffer);
      }
      buffer = "";
    } else if (c != '\r') {
      buffer += c;
    }
  }

  if (lastDataTime == 0 || millis() - lastDataTime > DATA_TIMEOUT) {
    hasValidPositionData = false;
    if (poseFilterState == FILTER_TRACKING) {
      resetPoseFilter(FILTER_REACQUIRE);
      debugFilterLog("Pose filter timeout, entering reacquire");
    }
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

  copyPose(parsedPosition, RawPosition);
  RawYaw = parsedYaw;

  if (updatePoseFilter(RawPosition, RawYaw)) {
    hasValidPositionData = true;
    lastDataTime = millis();
    publishFilteredPose();
  }
}

float Yaw_mapping(float inputYaw) {
  float theta = -inputYaw;
  return wrapAnglePi(theta);
}

void GoTo(float destination[3], float targetYaw) {
  if (!hasValidPositionData) {
    halt();
    SerialBT.println("等待有效定位数据...");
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
  return wrapAnglePi(diff);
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
