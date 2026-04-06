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
const float ORIENT_EXIT_TOLERANCE = 0.12f;
const float GO_CORRECT_TOLERANCE = 0.30f;
const float Yaw_Tolerance = 0.15f;
const float HEADING_KP = 35.0f;
const float TURN_BIAS_LIMIT_RATIO = 0.35f;
const float ORIENT_TURN_SPEED_SCALE = 0.75f;
const float YAW_ADJUST_TURN_SPEED_SCALE = 0.55f;
const unsigned long GO_STRAIGHT_MIN_HOLD_MS = 150;
const unsigned long WAITING_MSG_INTERVAL_MS = 500;
const unsigned long DBG_INTERVAL_MS = 200;

// 车端定位滤波参数
const float XY_BOUNDS_LIMIT = 1.20f;
const float XY_JUMP_REJECT_DIST = 0.35f;
const float REACQUIRE_ADJACENT_LIMIT = 0.20f;
const float FILTER_ALPHA_XY = 0.50f;
const float FILTER_ALPHA_Z = 0.25f;
const float FILTER_ALPHA_YAW = 0.45f;
const int REACQUIRE_REQUIRED_COUNT = 3;
const int SUSPICIOUS_FRAME_THRESHOLD = 2;
const float PATH_LOOKAHEAD_DISTANCE = 0.18f;
const float PATH_REACH_RADIUS = 0.08f;
const float PATH_ORIENT_EXIT_TOLERANCE = 0.15f;
const float PATH_TURN_IN_PLACE_THRESHOLD = 0.35f;
const float PATH_TRACK_KP_HEADING = 38.0f;
const float PATH_TRACK_KP_CROSSTRACK = 24.0f;
const float PATH_FORWARD_SPEED_SCALE = 0.85f;
const float PATH_TURN_SPEED_SCALE = 0.65f;

float reacquirePositions[REACQUIRE_REQUIRED_COUNT][3];
float reacquireYaws[REACQUIRE_REQUIRED_COUNT];
int reacquireCount = 0;
int suspiciousPoseCount = 0;

struct Waypoint {
  float x;
  float y;
};

const Waypoint PATTERN_S_POINTS[] = {
  {-0.75f, 0.85f},
  {0.75f, 0.85f},
  {0.75f, 0.25f},
  {-0.15f, 0.25f},
  {-0.15f, -0.25f},
  {0.75f, -0.25f},
  {0.75f, -0.85f},
  {-0.75f, -0.85f},
};

const Waypoint PATTERN_E_POINTS[] = {
  {0.75f, 0.85f},
  {-0.75f, 0.85f},
  {-0.75f, 0.00f},
  {0.45f, 0.00f},
  {-0.75f, 0.00f},
  {-0.75f, -0.85f},
  {0.75f, -0.85f},
};

const Waypoint PATTERN_U_POINTS[] = {
  {-0.75f, 0.85f},
  {-0.75f, -0.85f},
  {0.75f, -0.85f},
  {0.75f, 0.85f},
};

enum NavTaskType {
  NAV_TASK_POINT,
  NAV_TASK_PATTERN
};

enum PatternId {
  PATTERN_NONE,
  PATTERN_S,
  PATTERN_E,
  PATTERN_U
};

NavTaskType navTaskType = NAV_TASK_POINT;
PatternId activePattern = PATTERN_NONE;
const Waypoint *activePatternPoints = nullptr;
int activePatternCount = 0;
int activeWaypointIndex = 0;
float activePatternFinalYaw = 0.0f;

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
unsigned long goStraightEnterMs = 0;
unsigned long lastWaitingStatusMs = 0;

enum PoseFilterState {
  FILTER_UNINITIALIZED,
  FILTER_TRACKING,
  FILTER_REACQUIRE
};
PoseFilterState poseFilterState = FILTER_UNINITIALIZED;

BluetoothSerial SerialBT;

#define ENABLE_FILTER_DEBUG 0

unsigned long lastDbgTime = 0;
Moving_Stage lastDbgStage = ORIENT;
PoseFilterState lastDbgFilter = FILTER_UNINITIALIZED;
OperationMode lastDbgMode = MODE_NAVIGATION;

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

void setStage(Moving_Stage nextStage) {
  Stage = nextStage;
  if (nextStage == GO_STRAIGHT) {
    goStraightEnterMs = millis();
  }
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

const char *modeName(OperationMode mode) {
  return mode == MODE_NAVIGATION ? "NAV" : "BT";
}

const char *stageName(Moving_Stage stage) {
  switch (stage) {
    case ORIENT:
      return "ORIENT";
    case GO_STRAIGHT:
      return "GO";
    case YAW_ADJUST:
      return "YAW";
    case STOP:
    default:
      return "STOP";
  }
}

const char *filterName(PoseFilterState state) {
  switch (state) {
    case FILTER_UNINITIALIZED:
      return "UNINIT";
    case FILTER_TRACKING:
      return "TRACK";
    case FILTER_REACQUIRE:
    default:
      return "REACQ";
  }
}

float patternFinalYaw(const Waypoint *points, int count) {
  if (count < 2) {
    return Target_Yaw;
  }
  return atan2(points[count - 1].y - points[count - 2].y, points[count - 1].x - points[count - 2].x);
}

void setPointTask(float x, float y, float finalYaw) {
  navTaskType = NAV_TASK_POINT;
  activePattern = PATTERN_NONE;
  activePatternPoints = nullptr;
  activePatternCount = 0;
  activeWaypointIndex = 0;
  Destination[0] = x;
  Destination[1] = y;
  Target_Yaw = finalYaw;
  halt();
  currentMode = MODE_NAVIGATION;
  setStage(ORIENT);
}

void setPatternTask(PatternId patternId) {
  activePattern = patternId;
  navTaskType = NAV_TASK_PATTERN;
  activeWaypointIndex = 1;

  switch (patternId) {
    case PATTERN_S:
      activePatternPoints = PATTERN_S_POINTS;
      activePatternCount = sizeof(PATTERN_S_POINTS) / sizeof(PATTERN_S_POINTS[0]);
      break;
    case PATTERN_E:
      activePatternPoints = PATTERN_E_POINTS;
      activePatternCount = sizeof(PATTERN_E_POINTS) / sizeof(PATTERN_E_POINTS[0]);
      break;
    case PATTERN_U:
      activePatternPoints = PATTERN_U_POINTS;
      activePatternCount = sizeof(PATTERN_U_POINTS) / sizeof(PATTERN_U_POINTS[0]);
      break;
    case PATTERN_NONE:
    default:
      activePatternPoints = nullptr;
      activePatternCount = 0;
      activeWaypointIndex = 0;
      navTaskType = NAV_TASK_POINT;
      return;
  }

  activePatternFinalYaw = patternFinalYaw(activePatternPoints, activePatternCount);
  Destination[0] = activePatternPoints[activeWaypointIndex].x;
  Destination[1] = activePatternPoints[activeWaypointIndex].y;
  Target_Yaw = activePatternFinalYaw;
  halt();
  currentMode = MODE_NAVIGATION;
  setStage(ORIENT);
}

bool isPoseInBounds(const float pose[3]) {
  return abs(pose[0]) <= XY_BOUNDS_LIMIT && abs(pose[1]) <= XY_BOUNDS_LIMIT;
}

void computeDebugMetrics(float &targetDistance, float &angleToTarget, float &yawErr) {
  float dx = Destination[0] - Position[0];
  float dy = Destination[1] - Position[1];
  targetDistance = sqrt(dx * dx + dy * dy);
  if (targetDistance > 1e-4f) {
    angleToTarget = Min_Angle_Diff(Yaw, atan2(dy, dx));
  } else {
    angleToTarget = 0.0f;
  }
  yawErr = Min_Angle_Diff(Yaw, Target_Yaw);
}

void emitDebugLine(bool force) {
  unsigned long now = millis();
  bool stateChanged =
    Stage != lastDbgStage ||
    poseFilterState != lastDbgFilter ||
    currentMode != lastDbgMode;

  if (!force && !stateChanged && now - lastDbgTime < DBG_INTERVAL_MS) {
    return;
  }

  float targetDistance = 0.0f;
  float angleToTarget = 0.0f;
  float yawErr = 0.0f;
  computeDebugMetrics(targetDistance, angleToTarget, yawErr);

  SerialBT.print("#DBG,");
  SerialBT.print(now);
  SerialBT.print(',');
  SerialBT.print(modeName(currentMode));
  SerialBT.print(',');
  SerialBT.print(stageName(Stage));
  SerialBT.print(',');
  SerialBT.print(filterName(poseFilterState));
  SerialBT.print(',');
  SerialBT.print(targetDistance, 4);
  SerialBT.print(',');
  SerialBT.print(angleToTarget, 4);
  SerialBT.print(',');
  SerialBT.print(yawErr, 4);
  SerialBT.print(',');
  SerialBT.print(RawPosition[0], 4);
  SerialBT.print(',');
  SerialBT.print(RawPosition[1], 4);
  SerialBT.print(',');
  SerialBT.print(FilteredPosition[0], 4);
  SerialBT.print(',');
  SerialBT.println(FilteredPosition[1], 4);

  lastDbgTime = now;
  lastDbgStage = Stage;
  lastDbgFilter = poseFilterState;
  lastDbgMode = currentMode;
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
    suspiciousPoseCount = 0;
  }

  if (poseFilterState == FILTER_TRACKING) {
    bool inBounds = isPoseInBounds(rawPose);
    float jumpDistance = planarDistance(rawPose, FilteredPosition);
    bool jumpRejected = jumpDistance > XY_JUMP_REJECT_DIST;
    if (!inBounds || jumpRejected) {
      suspiciousPoseCount++;
      if (suspiciousPoseCount < SUSPICIOUS_FRAME_THRESHOLD) {
        debugFilterLog("Single suspicious frame held");
        return false;
      }
      resetPoseFilter(FILTER_REACQUIRE);
      appendReacquireSample(rawPose, rawYaw);
      hasValidPositionData = false;
      suspiciousPoseCount = 0;
      debugFilterLog("Suspicious frames threshold hit, entering reacquire");
      return false;
    }

    suspiciousPoseCount = 0;
    applyFilteredPoseUpdate(rawPose, rawYaw);
    return true;
  }

  if (!isPoseInBounds(rawPose)) {
    resetPoseFilter(FILTER_REACQUIRE);
    hasValidPositionData = false;
    suspiciousPoseCount = 0;
    debugFilterLog("Reacquire cleared by out-of-bounds pose");
    return false;
  }

  if (reacquireCount > 0) {
    float adjacentDistance = planarDistance(rawPose, reacquirePositions[reacquireCount - 1]);
    if (adjacentDistance > REACQUIRE_ADJACENT_LIMIT) {
      resetPoseFilter(FILTER_REACQUIRE);
      appendReacquireSample(rawPose, rawYaw);
      hasValidPositionData = false;
      suspiciousPoseCount = 0;
      debugFilterLog("Reacquire window restarted");
      return false;
    }
  }

  appendReacquireSample(rawPose, rawYaw);
  bool relocked = initializeFromReacquireSamples();
  if (relocked) {
    suspiciousPoseCount = 0;
  }
  return relocked;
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
  setStage(ORIENT);
}

void loop() {
  checkBluetooth();
  Update_Position();

  if (currentMode == MODE_NAVIGATION) {
    GoTo(Destination, Target_Yaw);
  }

  emitDebugLine(false);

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
      setStage(ORIENT);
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
      setPointTask(1.0f, 1.0f, Target_Yaw);
      SerialBT.println("Destination updated, switching to NAVIGATION mode");
      break;
    case '4':
      setPointTask(-1.0f, 1.0f, Target_Yaw);
      SerialBT.println("Destination updated, switching to NAVIGATION mode");
      break;
    case '5':
      setPointTask(-1.0f, -1.0f, Target_Yaw);
      SerialBT.println("Destination updated, switching to NAVIGATION mode");
      break;
    case '6':
      setPointTask(1.0f, -1.0f, Target_Yaw);
      SerialBT.println("Destination updated, switching to NAVIGATION mode");
      break;
    case '7':
      setPointTask(0.0f, 0.0f, Target_Yaw);
      SerialBT.println("Destination updated, switching to NAVIGATION mode");
      break;
    case 's':
      setPatternTask(PATTERN_S);
      SerialBT.println("Pattern S started");
      break;
    case 'e':
      setPatternTask(PATTERN_E);
      SerialBT.println("Pattern E started");
      break;
    case 'u':
      setPatternTask(PATTERN_U);
      SerialBT.println("Pattern U started");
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
    suspiciousPoseCount = 0;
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
    setPointTask(0.8f, 0.8f, Target_Yaw);
    SerialBT.println("Destination updated, switching to NAVIGATION mode");
  } else if (cmd == "B") {
    SerialBT.println("执行B操作");
    setPointTask(-0.8f, 0.8f, Target_Yaw);
    SerialBT.println("Destination updated, switching to NAVIGATION mode");
  } else if (cmd == "C") {
    SerialBT.println("执行C操作");
    setPointTask(0.8f, -0.8f, Target_Yaw);
    SerialBT.println("Destination updated, switching to NAVIGATION mode");
  } else if (cmd == "D") {
    SerialBT.println("执行D操作");
    setPointTask(-0.8f, -0.8f, Target_Yaw);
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

void followYawAdjust(float finalYaw) {
  float yawDiff = Min_Angle_Diff(Yaw, finalYaw);
  if (abs(yawDiff) >= Yaw_Tolerance) {
    if (yawDiff > 0) {
      left(car_speed * PATH_TURN_SPEED_SCALE);
    } else {
      right(car_speed * PATH_TURN_SPEED_SCALE);
    }
  } else {
    halt();
    setStage(STOP);
  }
}

void followPointTask(float destination[3], float targetYaw) {
  float dx = destination[0] - Position[0];
  float dy = destination[1] - Position[1];
  float targetDistance = sqrt(dx * dx + dy * dy);
  float headingError = targetDistance > 1e-4f ? Min_Angle_Diff(Yaw, atan2(dy, dx)) : 0.0f;

  if (Stage == STOP && targetDistance > Distance_Tolerance) {
    setStage(ORIENT);
  }

  switch (Stage) {
    case ORIENT:
      if (abs(headingError) >= PATH_ORIENT_EXIT_TOLERANCE) {
        if (headingError > 0.0f) {
          left(car_speed * PATH_TURN_SPEED_SCALE);
        } else {
          right(car_speed * PATH_TURN_SPEED_SCALE);
        }
      } else {
        setStage(GO_STRAIGHT);
      }
      break;

    case GO_STRAIGHT:
      if (targetDistance < Distance_Tolerance) {
        setStage(YAW_ADJUST);
      } else if (abs(headingError) > PATH_TURN_IN_PLACE_THRESHOLD) {
        setStage(ORIENT);
      } else {
        float forwardSpeed = car_speed * PATH_FORWARD_SPEED_SCALE;
        float maxBias = forwardSpeed * TURN_BIAS_LIMIT_RATIO;
        float turnBias = constrain(PATH_TRACK_KP_HEADING * headingError, -maxBias, maxBias);
        driveDifferential(forwardSpeed - turnBias, forwardSpeed + turnBias);
      }
      break;

    case YAW_ADJUST:
      followYawAdjust(targetYaw);
      break;

    case STOP:
      halt();
      break;
  }
}

bool updatePatternProgress() {
  if (activePatternPoints == nullptr || activePatternCount < 2) {
    return false;
  }

  if (activeWaypointIndex >= activePatternCount) {
    return false;
  }

  Waypoint start = activePatternPoints[max(activeWaypointIndex - 1, 0)];
  Waypoint target = activePatternPoints[activeWaypointIndex];
  float segDx = target.x - start.x;
  float segDy = target.y - start.y;
  float segLenSq = segDx * segDx + segDy * segDy;
  float distToTarget = sqrt((target.x - Position[0]) * (target.x - Position[0]) + (target.y - Position[1]) * (target.y - Position[1]));

  float projection = 0.0f;
  if (segLenSq > 1e-6f) {
    projection = ((Position[0] - start.x) * segDx + (Position[1] - start.y) * segDy) / segLenSq;
  }

  if (distToTarget <= PATH_REACH_RADIUS || projection >= 1.0f) {
    if (activeWaypointIndex < activePatternCount - 1) {
      activeWaypointIndex++;
      Destination[0] = activePatternPoints[activeWaypointIndex].x;
      Destination[1] = activePatternPoints[activeWaypointIndex].y;
      setStage(GO_STRAIGHT);
      return true;
    }
    setStage(YAW_ADJUST);
    return true;
  }

  return false;
}

void followPatternTask() {
  if (activePatternPoints == nullptr || activePatternCount < 2) {
    halt();
    setStage(STOP);
    return;
  }

  if (Stage == STOP) {
    halt();
    return;
  }

  if (Stage == YAW_ADJUST) {
    followYawAdjust(activePatternFinalYaw);
    return;
  }

  updatePatternProgress();
  if (Stage == STOP) {
    halt();
    return;
  }

  if (Stage == YAW_ADJUST) {
    followYawAdjust(activePatternFinalYaw);
    return;
  }

  Waypoint start = activePatternPoints[max(activeWaypointIndex - 1, 0)];
  Waypoint target = activePatternPoints[activeWaypointIndex];
  Destination[0] = target.x;
  Destination[1] = target.y;

  float segDx = target.x - start.x;
  float segDy = target.y - start.y;
  float segLen = sqrt(segDx * segDx + segDy * segDy);
  if (segLen < 1e-5f) {
    setStage(STOP);
    halt();
    return;
  }

  float projection = ((Position[0] - start.x) * segDx + (Position[1] - start.y) * segDy) / (segLen * segLen);
  float clampedProjection = constrain(projection, 0.0f, 1.0f);
  float lookaheadProjection = min(1.0f, clampedProjection + PATH_LOOKAHEAD_DISTANCE / segLen);

  float lookaheadX = start.x + segDx * lookaheadProjection;
  float lookaheadY = start.y + segDy * lookaheadProjection;
  float headingError = Min_Angle_Diff(Yaw, atan2(lookaheadY - Position[1], lookaheadX - Position[0]));
  float crossTrackError = (segDx * (Position[1] - start.y) - segDy * (Position[0] - start.x)) / segLen;

  if (Stage == ORIENT) {
    if (abs(headingError) >= PATH_ORIENT_EXIT_TOLERANCE) {
      if (headingError > 0.0f) {
        left(car_speed * PATH_TURN_SPEED_SCALE);
      } else {
        right(car_speed * PATH_TURN_SPEED_SCALE);
      }
      return;
    }
    setStage(GO_STRAIGHT);
  }

  if (abs(headingError) > PATH_TURN_IN_PLACE_THRESHOLD) {
    setStage(ORIENT);
    if (headingError > 0.0f) {
      left(car_speed * PATH_TURN_SPEED_SCALE);
    } else {
      right(car_speed * PATH_TURN_SPEED_SCALE);
    }
    return;
  }

  setStage(GO_STRAIGHT);
  float forwardSpeed = car_speed * PATH_FORWARD_SPEED_SCALE;
  float maxBias = forwardSpeed * TURN_BIAS_LIMIT_RATIO;
  float turnBias = constrain(
    PATH_TRACK_KP_HEADING * headingError - PATH_TRACK_KP_CROSSTRACK * crossTrackError,
    -maxBias,
    maxBias
  );
  driveDifferential(forwardSpeed - turnBias, forwardSpeed + turnBias);
}

void GoTo(float destination[3], float targetYaw) {
  if (!hasValidPositionData) {
    halt();
    if (millis() - lastWaitingStatusMs >= WAITING_MSG_INTERVAL_MS) {
      SerialBT.println("等待有效定位数据...");
      lastWaitingStatusMs = millis();
    }
    return;
  }

  if (navTaskType == NAV_TASK_PATTERN) {
    followPatternTask();
  } else {
    followPointTask(destination, targetYaw);
  }
}

float Min_Angle_Diff(float angle, float angleTarget) {
  float diff = angleTarget - angle;
  return wrapAnglePi(diff);
}

void setWheelPwm(int forwardChannel, int reverseChannel, float velocity) {
  float clampedVelocity = constrain(velocity, -100.0f, 100.0f);
  int pwmValue = int(2.55f * abs(clampedVelocity));
  if (clampedVelocity >= 0.0f) {
    ledcWrite(forwardChannel, pwmValue);
    ledcWrite(reverseChannel, 0);
  } else {
    ledcWrite(forwardChannel, 0);
    ledcWrite(reverseChannel, pwmValue);
  }
}

void driveDifferential(float leftVelocity, float rightVelocity) {
  setWheelPwm(pwm_channel_L2, pwm_channel_L1, leftVelocity * LR_Speed_Gain);
  setWheelPwm(pwm_channel_R2, pwm_channel_R1, rightVelocity);
}

void left(float velocity) {
  float turnVelocity = 0.62f * velocity;
  driveDifferential(-turnVelocity, turnVelocity);
}

void right(float velocity) {
  float turnVelocity = 0.62f * velocity;
  driveDifferential(turnVelocity, -turnVelocity);
}

void back(float velocity) {
  driveDifferential(-velocity, -velocity);
}

void forward(float velocity) {
  driveDifferential(velocity, velocity);
}

void halt() {
  ledcWrite(pwm_channel_L1, 0);
  ledcWrite(pwm_channel_L2, 0);
  ledcWrite(pwm_channel_R1, 0);
  ledcWrite(pwm_channel_R2, 0);
}
