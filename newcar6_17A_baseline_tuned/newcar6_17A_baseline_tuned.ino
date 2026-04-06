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

bool hasValidPositionData = false;             // 标记当前是否仍有可导航位姿
unsigned long lastDataTime = 0;                // 记录最后一次收到可信滤波位姿的时间
unsigned long lastPosePublishTime = 0;         // 记录最后一次回传坐标的时间
const unsigned long POSE_DEGRADED_TIMEOUT_MS = 350;
const unsigned long POSE_LOST_TIMEOUT_MS = 900;
const unsigned long DEGRADED_GO_HOLD_MS = 220;
const unsigned long HELD_POSE_PUBLISH_INTERVAL_MS = 200;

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
const float ORIENT_EXIT_TOLERANCE = 0.22f;
const float GO_REENTER_ORIENT_TOLERANCE = 0.60f;
const float Yaw_Tolerance = 0.15f;
const float HEADING_KP = 18.0f;
const float TURN_BIAS_LIMIT_RATIO = 0.18f;
const float ORIENT_TURN_SPEED_SCALE = 0.45f;
const float YAW_ADJUST_TURN_SPEED_SCALE = 0.55f;
const unsigned long GO_STRAIGHT_MIN_HOLD_MS = 350;
const unsigned long WAITING_MSG_INTERVAL_MS = 500;
const unsigned long DBG_INTERVAL_MS = 200;
const bool ENABLE_FINAL_YAW_ADJUST = false;

// 车端定位滤波参数
const float XY_BOUNDS_LIMIT = 1.20f;
const float XY_JUMP_REJECT_DIST = 0.35f;
const float REACQUIRE_ADJACENT_LIMIT = 0.25f;
const float FILTER_ALPHA_XY = 0.55f;
const float FILTER_ALPHA_Z = 0.30f;
const float FILTER_ALPHA_YAW = 0.18f;
const float YAW_STEP_REJECT = 0.50f;
const float YAW_STEP_REJECT_POSITION_WINDOW = 0.10f;
const int REACQUIRE_REQUIRED_COUNT = 2;
const int SUSPICIOUS_FRAME_THRESHOLD = 4;

float reacquirePositions[REACQUIRE_REQUIRED_COUNT][3];
float reacquireYaws[REACQUIRE_REQUIRED_COUNT];
int reacquireCount = 0;
int suspiciousPoseCount = 0;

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
  FILTER_TRACKING,
  FILTER_DEGRADED,
  FILTER_LOST
};
PoseFilterState poseFilterState = FILTER_LOST;

enum FilterUpdateResult {
  FILTER_RESULT_INVALID,
  FILTER_RESULT_HELD,
  FILTER_RESULT_UPDATED
};

BluetoothSerial SerialBT;

#define ENABLE_FILTER_DEBUG 0

unsigned long lastDbgTime = 0;
Moving_Stage lastDbgStage = ORIENT;
PoseFilterState lastDbgFilter = FILTER_LOST;
OperationMode lastDbgMode = MODE_NAVIGATION;
unsigned long degradedHoldUntilMs = 0;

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

void enterDegraded(bool preserveMotion) {
  if (poseFilterState != FILTER_DEGRADED) {
    resetPoseFilter(FILTER_DEGRADED);
  }
  hasValidPositionData = true;
  if (preserveMotion && currentMode == MODE_NAVIGATION && Stage == GO_STRAIGHT) {
    degradedHoldUntilMs = millis() + DEGRADED_GO_HOLD_MS;
  } else {
    degradedHoldUntilMs = 0;
  }
}

void enterLost() {
  if (poseFilterState != FILTER_LOST) {
    resetPoseFilter(FILTER_LOST);
  }
  hasValidPositionData = false;
  degradedHoldUntilMs = 0;
  suspiciousPoseCount = 0;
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
    case FILTER_TRACKING:
      return "TRACK";
    case FILTER_DEGRADED:
      return "DEGRADED";
    case FILTER_LOST:
    default:
      return "LOST";
  }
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
  lastPosePublishTime = millis();
}

void initializeFilteredPose(const float pose[3], float yaw) {
  copyPose(pose, FilteredPosition);
  FilteredYaw = wrapAnglePi(yaw);
  copyPose(FilteredPosition, Position);
  Yaw = FilteredYaw;
}

void applyFilteredPoseUpdate(const float rawPose[3], float rawYaw, bool updateYaw = true) {
  FilteredPosition[0] += FILTER_ALPHA_XY * (rawPose[0] - FilteredPosition[0]);
  FilteredPosition[1] += FILTER_ALPHA_XY * (rawPose[1] - FilteredPosition[1]);
  FilteredPosition[2] += FILTER_ALPHA_Z * (rawPose[2] - FilteredPosition[2]);
  if (updateYaw) {
    FilteredYaw = lowPassAngle(FilteredYaw, rawYaw, FILTER_ALPHA_YAW);
  }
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

FilterUpdateResult updatePoseFilter(const float rawPose[3], float rawYaw) {
  bool hasTrackedPose = lastDataTime > 0 || poseFilterState == FILTER_TRACKING || poseFilterState == FILTER_DEGRADED;
  bool inBounds = isPoseInBounds(rawPose);
  float jumpDistance = hasTrackedPose ? planarDistance(rawPose, FilteredPosition) : 0.0f;
  bool jumpRejected = hasTrackedPose && jumpDistance > XY_JUMP_REJECT_DIST;
  float yawStep = hasTrackedPose ? abs(wrapAnglePi(rawYaw - FilteredYaw)) : 0.0f;
  bool rejectYawOnly =
    hasTrackedPose &&
    yawStep > YAW_STEP_REJECT &&
    jumpDistance < YAW_STEP_REJECT_POSITION_WINDOW;
  bool positionReliable = inBounds && !jumpRejected;

  if (poseFilterState == FILTER_TRACKING) {
    if (!positionReliable) {
      suspiciousPoseCount++;
      if (suspiciousPoseCount >= SUSPICIOUS_FRAME_THRESHOLD) {
        enterDegraded(true);
        debugFilterLog("Tracking degraded by repeated suspicious frames");
      } else {
        debugFilterLog("Suspicious position frame held");
      }
      return FILTER_RESULT_HELD;
    }

    suspiciousPoseCount = 0;
    applyFilteredPoseUpdate(rawPose, rawYaw, !rejectYawOnly);
    if (rejectYawOnly) {
      debugFilterLog("Yaw spike held while position tracking");
    }
    return FILTER_RESULT_UPDATED;
  }

  if (!positionReliable) {
    if (poseFilterState != FILTER_LOST) {
      enterDegraded(Stage == GO_STRAIGHT);
    }
    debugFilterLog("Holding degraded pose while waiting for reliable position");
    return poseFilterState == FILTER_DEGRADED ? FILTER_RESULT_HELD : FILTER_RESULT_INVALID;
  }

  float sampleYaw = rejectYawOnly ? FilteredYaw : rawYaw;
  if (reacquireCount > 0) {
    float adjacentDistance = planarDistance(rawPose, reacquirePositions[reacquireCount - 1]);
    if (adjacentDistance > REACQUIRE_ADJACENT_LIMIT) {
      clearReacquireBuffer();
      debugFilterLog("Relock window restarted");
    }
  }

  appendReacquireSample(rawPose, sampleYaw);
  bool relocked = initializeFromReacquireSamples();
  if (relocked) {
    suspiciousPoseCount = 0;
    degradedHoldUntilMs = 0;
    hasValidPositionData = true;
    return FILTER_RESULT_UPDATED;
  }

  if (poseFilterState != FILTER_LOST) {
    enterDegraded(Stage == GO_STRAIGHT);
    return FILTER_RESULT_HELD;
  }

  return FILTER_RESULT_INVALID;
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
  lastPosePublishTime = 0;
  resetPoseFilter(FILTER_LOST);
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
      Destination[0] = 1.0f;
      Destination[1] = 1.0f;
      halt();
      currentMode = MODE_NAVIGATION;
      setStage(ORIENT);
      SerialBT.println("Destination updated, switching to NAVIGATION mode");
      break;
    case '4':
      Destination[0] = -1.0f;
      Destination[1] = 1.0f;
      halt();
      currentMode = MODE_NAVIGATION;
      setStage(ORIENT);
      SerialBT.println("Destination updated, switching to NAVIGATION mode");
      break;
    case '5':
      Destination[0] = -1.0f;
      Destination[1] = -1.0f;
      halt();
      currentMode = MODE_NAVIGATION;
      setStage(ORIENT);
      SerialBT.println("Destination updated, switching to NAVIGATION mode");
      break;
    case '6':
      Destination[0] = 1.0f;
      Destination[1] = -1.0f;
      halt();
      currentMode = MODE_NAVIGATION;
      setStage(ORIENT);
      SerialBT.println("Destination updated, switching to NAVIGATION mode");
      break;
    case '7':
      Destination[0] = 0.0f;
      Destination[1] = 0.0f;
      halt();
      currentMode = MODE_NAVIGATION;
      setStage(ORIENT);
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

  unsigned long now = millis();
  if (lastDataTime == 0) {
    enterLost();
  } else {
    unsigned long staleMs = now - lastDataTime;
    if (staleMs > POSE_LOST_TIMEOUT_MS) {
      enterLost();
    } else if (staleMs > POSE_DEGRADED_TIMEOUT_MS && poseFilterState == FILTER_TRACKING) {
      enterDegraded(Stage == GO_STRAIGHT);
      debugFilterLog("Pose filter entered degraded window");
    }
  }

  if (poseFilterState == FILTER_DEGRADED && now - lastPosePublishTime >= HELD_POSE_PUBLISH_INTERVAL_MS) {
    publishFilteredPose();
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
    setStage(ORIENT);
    SerialBT.println("Destination updated, switching to NAVIGATION mode");
  } else if (cmd == "B") {
    SerialBT.println("执行B操作");
    Destination[0] = -0.8f;
    Destination[1] = 0.8f;
    halt();
    currentMode = MODE_NAVIGATION;
    setStage(ORIENT);
    SerialBT.println("Destination updated, switching to NAVIGATION mode");
  } else if (cmd == "C") {
    SerialBT.println("执行C操作");
    Destination[0] = 0.8f;
    Destination[1] = -0.8f;
    halt();
    currentMode = MODE_NAVIGATION;
    setStage(ORIENT);
    SerialBT.println("Destination updated, switching to NAVIGATION mode");
  } else if (cmd == "D") {
    SerialBT.println("执行D操作");
    Destination[0] = -0.8f;
    Destination[1] = -0.8f;
    halt();
    currentMode = MODE_NAVIGATION;
    setStage(ORIENT);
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

  FilterUpdateResult filterResult = updatePoseFilter(RawPosition, RawYaw);
  if (filterResult == FILTER_RESULT_UPDATED) {
    hasValidPositionData = true;
    lastDataTime = millis();
    publishFilteredPose();
  } else if (filterResult == FILTER_RESULT_HELD && poseFilterState != FILTER_LOST) {
    hasValidPositionData = true;
  }
}

float Yaw_mapping(float inputYaw) {
  float theta = -inputYaw;
  return wrapAnglePi(theta);
}

void GoTo(float destination[3], float targetYaw) {
  if (poseFilterState == FILTER_LOST) {
    halt();
    if (millis() - lastWaitingStatusMs >= WAITING_MSG_INTERVAL_MS) {
      SerialBT.println("等待有效定位数据...");
      lastWaitingStatusMs = millis();
    }
    return;
  }

  if (poseFilterState == FILTER_DEGRADED) {
    if (Stage == GO_STRAIGHT && millis() <= degradedHoldUntilMs) {
      return;
    }
    halt();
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
      if (abs(angle_diff) >= ORIENT_EXIT_TOLERANCE) {
        if (angle_diff > 0) {
          left(car_speed * ORIENT_TURN_SPEED_SCALE);
        } else {
          right(car_speed * ORIENT_TURN_SPEED_SCALE);
        }
      } else {
        halt();
        setStage(GO_STRAIGHT);
      }
      break;

    case GO_STRAIGHT:
      if (Target_Distance < Distance_Tolerance) {
        halt();
        if (ENABLE_FINAL_YAW_ADJUST) {
          setStage(YAW_ADJUST);
        } else {
          setStage(STOP);
        }
      } else {
        bool holdStraight = millis() - goStraightEnterMs < GO_STRAIGHT_MIN_HOLD_MS;
        float absAngleDiff = abs(angle_diff);

        if (!holdStraight && absAngleDiff > GO_REENTER_ORIENT_TOLERANCE) {
          setStage(ORIENT);
        } else {
          if (absAngleDiff <= ORIENT_EXIT_TOLERANCE) {
            forward(car_speed);
          } else {
            float forwardSpeed = car_speed;
            float maxBias = forwardSpeed * TURN_BIAS_LIMIT_RATIO;
            float turnBias = constrain(HEADING_KP * angle_diff, -maxBias, maxBias);
            driveDifferential(forwardSpeed - turnBias, forwardSpeed + turnBias);
          }
        }
      }
      break;

    case YAW_ADJUST:
      if (abs(Min_Angle_Diff(Yaw, targetYaw)) >= Yaw_Tolerance) {
        if (Min_Angle_Diff(Yaw, targetYaw) > 0) {
          left(car_speed * YAW_ADJUST_TURN_SPEED_SCALE);
        } else {
          right(car_speed * YAW_ADJUST_TURN_SPEED_SCALE);
        }
      } else {
        halt();
        setStage(STOP);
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
