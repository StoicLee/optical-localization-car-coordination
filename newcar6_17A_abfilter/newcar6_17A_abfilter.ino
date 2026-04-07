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
// 方案：3点鲁棒预处理 + alpha-beta 跟踪器 + 动态门控 + 短时断流预测
const float XY_BOUNDS_LIMIT = 1.20f;
const int MEAS_MEDIAN_WINDOW = 3;
const float AB_ALPHA_XY = 0.68f;
const float AB_BETA_XY = 0.045f;
const float AB_ALPHA_Z = 0.28f;
const float AB_ALPHA_YAW = 0.55f;
const float AB_BETA_YAW = 0.035f;
const float TRACK_GATE_BASE_XY = 0.10f;
const float TRACK_GATE_GAIN_XY = 0.60f;
const float TRACK_GATE_BASE_YAW = 0.20f;
const float TRACK_GATE_GAIN_YAW = 1.80f;
const float TRACK_HARD_GATE_MULTIPLIER = 2.5f;
const int MAX_SEQUENTIAL_HARD_REJECTS = 4;
const unsigned long BLIND_PREDICT_START_MS = 30;
const unsigned long PREDICT_VALID_MS = 320;
const unsigned long TRACK_RESET_TIMEOUT_MS = 650;
const float VELOCITY_DECAY_WHEN_BLIND = 0.992f;
const float YAWRATE_DECAY_WHEN_BLIND = 0.988f;
const float MAX_TRACK_SPEED = 1.60f;
const float MAX_TRACK_YAWRATE = 4.50f;
const int REACQUIRE_REQUIRED_COUNT = 3;
const float REACQUIRE_SPREAD_LIMIT = 0.35f;

float reacquirePositions[REACQUIRE_REQUIRED_COUNT][3];
float reacquireYaws[REACQUIRE_REQUIRED_COUNT];
int reacquireCount = 0;

float measWindowPositions[MEAS_MEDIAN_WINDOW][3];
float measWindowYaws[MEAS_MEDIAN_WINDOW];
int measWindowCount = 0;
int measWindowIndex = 0;

float FilteredVelocity[3] = {0.0f, 0.0f, 0.0f};
float FilteredYawRate = 0.0f;
unsigned long trackerLastPredictTime = 0;
int sequentialHardRejects = 0;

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
  FILTER_PREDICT_ONLY,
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

void clearMeasurementWindow() {
  measWindowCount = 0;
  measWindowIndex = 0;
}

void clearReacquireBuffer() {
  reacquireCount = 0;
}

void resetTrackerMotion() {
  FilteredVelocity[0] = 0.0f;
  FilteredVelocity[1] = 0.0f;
  FilteredVelocity[2] = 0.0f;
  FilteredYawRate = 0.0f;
}

void resetPoseFilter(PoseFilterState nextState) {
  poseFilterState = nextState;
  clearReacquireBuffer();
  sequentialHardRejects = 0;
  if (nextState == FILTER_REACQUIRE || nextState == FILTER_UNINITIALIZED) {
    clearMeasurementWindow();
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

float clampFloat(float value, float lowerBound, float upperBound) {
  return max(lowerBound, min(upperBound, value));
}

float planarDistance(const float poseA[3], const float poseB[3]) {
  float dx = poseA[0] - poseB[0];
  float dy = poseA[1] - poseB[1];
  return sqrt(dx * dx + dy * dy);
}

bool isPoseInBounds(const float pose[3]) {
  return fabs(pose[0]) <= XY_BOUNDS_LIMIT && fabs(pose[1]) <= XY_BOUNDS_LIMIT;
}

float medianOf3(float a, float b, float c) {
  if (a > b) {
    float tmp = a;
    a = b;
    b = tmp;
  }
  if (b > c) {
    float tmp = b;
    b = c;
    c = tmp;
  }
  if (a > b) {
    float tmp = a;
    a = b;
    b = tmp;
  }
  return b;
}

float circularMean(const float *angles, int count) {
  float cosSum = 0.0f;
  float sinSum = 0.0f;
  for (int i = 0; i < count; ++i) {
    cosSum += cos(angles[i]);
    sinSum += sin(angles[i]);
  }
  return atan2(sinSum, cosSum);
}

void pushMeasurementSample(const float pose[3], float yaw) {
  copyPose(pose, measWindowPositions[measWindowIndex]);
  measWindowYaws[measWindowIndex] = wrapAnglePi(yaw);
  measWindowIndex = (measWindowIndex + 1) % MEAS_MEDIAN_WINDOW;
  if (measWindowCount < MEAS_MEDIAN_WINDOW) {
    measWindowCount++;
  }
}

void getRobustMeasurement(float pose[3], float &yaw) {
  if (measWindowCount <= 0) {
    pose[0] = 0.0f;
    pose[1] = 0.0f;
    pose[2] = 0.0f;
    yaw = 0.0f;
    return;
  }

  if (measWindowCount < 3) {
    pose[0] = 0.0f;
    pose[1] = 0.0f;
    pose[2] = 0.0f;
    for (int i = 0; i < measWindowCount; ++i) {
      pose[0] += measWindowPositions[i][0];
      pose[1] += measWindowPositions[i][1];
      pose[2] += measWindowPositions[i][2];
    }
    float invCount = 1.0f / measWindowCount;
    pose[0] *= invCount;
    pose[1] *= invCount;
    pose[2] *= invCount;
    yaw = circularMean(measWindowYaws, measWindowCount);
    return;
  }

  pose[0] = medianOf3(measWindowPositions[0][0], measWindowPositions[1][0], measWindowPositions[2][0]);
  pose[1] = medianOf3(measWindowPositions[0][1], measWindowPositions[1][1], measWindowPositions[2][1]);
  pose[2] = medianOf3(measWindowPositions[0][2], measWindowPositions[1][2], measWindowPositions[2][2]);
  yaw = circularMean(measWindowYaws, measWindowCount);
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

void clampTrackerMotion() {
  float planarSpeed = sqrt(FilteredVelocity[0] * FilteredVelocity[0] + FilteredVelocity[1] * FilteredVelocity[1]);
  if (planarSpeed > MAX_TRACK_SPEED && planarSpeed > 1e-5f) {
    float scale = MAX_TRACK_SPEED / planarSpeed;
    FilteredVelocity[0] *= scale;
    FilteredVelocity[1] *= scale;
  }
  FilteredYawRate = clampFloat(FilteredYawRate, -MAX_TRACK_YAWRATE, MAX_TRACK_YAWRATE);
}

void initializeTrackerState(const float pose[3], float yaw, unsigned long nowMs) {
  initializeFilteredPose(pose, yaw);
  resetTrackerMotion();
  trackerLastPredictTime = nowMs;
  poseFilterState = FILTER_TRACKING;
}

void predictTrackerTo(unsigned long nowMs, bool decayMotion) {
  if (trackerLastPredictTime == 0) {
    trackerLastPredictTime = nowMs;
    copyPose(FilteredPosition, Position);
    Yaw = FilteredYaw;
    return;
  }

  if (nowMs <= trackerLastPredictTime) {
    copyPose(FilteredPosition, Position);
    Yaw = FilteredYaw;
    return;
  }

  float dt = (nowMs - trackerLastPredictTime) * 0.001f;
  dt = clampFloat(dt, 0.0f, 0.20f);

  FilteredPosition[0] += FilteredVelocity[0] * dt;
  FilteredPosition[1] += FilteredVelocity[1] * dt;
  FilteredYaw = wrapAnglePi(FilteredYaw + FilteredYawRate * dt);

  if (decayMotion) {
    FilteredVelocity[0] *= VELOCITY_DECAY_WHEN_BLIND;
    FilteredVelocity[1] *= VELOCITY_DECAY_WHEN_BLIND;
    FilteredYawRate *= YAWRATE_DECAY_WHEN_BLIND;
  }

  trackerLastPredictTime = nowMs;
  copyPose(FilteredPosition, Position);
  Yaw = FilteredYaw;
}

float computeXYGate(float dt) {
  return TRACK_GATE_BASE_XY + TRACK_GATE_GAIN_XY * dt;
}

float computeYawGate(float dt) {
  return TRACK_GATE_BASE_YAW + TRACK_GATE_GAIN_YAW * dt;
}

void appendReacquireSample(const float pose[3], float yaw) {
  if (reacquireCount < REACQUIRE_REQUIRED_COUNT) {
    copyPose(pose, reacquirePositions[reacquireCount]);
    reacquireYaws[reacquireCount] = wrapAnglePi(yaw);
    reacquireCount++;
    return;
  }

  for (int i = 1; i < REACQUIRE_REQUIRED_COUNT; ++i) {
    copyPose(reacquirePositions[i], reacquirePositions[i - 1]);
    reacquireYaws[i - 1] = reacquireYaws[i];
  }

  copyPose(pose, reacquirePositions[REACQUIRE_REQUIRED_COUNT - 1]);
  reacquireYaws[REACQUIRE_REQUIRED_COUNT - 1] = wrapAnglePi(yaw);
}

bool initializeFromReacquireSamples(unsigned long nowMs) {
  if (reacquireCount < REACQUIRE_REQUIRED_COUNT) {
    return false;
  }

  float meanPose[3] = {0.0f, 0.0f, 0.0f};
  for (int i = 0; i < reacquireCount; ++i) {
    meanPose[0] += reacquirePositions[i][0];
    meanPose[1] += reacquirePositions[i][1];
    meanPose[2] += reacquirePositions[i][2];
  }

  float invCount = 1.0f / reacquireCount;
  meanPose[0] *= invCount;
  meanPose[1] *= invCount;
  meanPose[2] *= invCount;

  float maxSpread = 0.0f;
  for (int i = 0; i < reacquireCount; ++i) {
    maxSpread = max(maxSpread, planarDistance(reacquirePositions[i], meanPose));
  }

  if (maxSpread > REACQUIRE_SPREAD_LIMIT) {
    return false;
  }

  initializeTrackerState(meanPose, circularMean(reacquireYaws, reacquireCount), nowMs);
  clearReacquireBuffer();
  sequentialHardRejects = 0;
  debugFilterLog("Pose filter relocked");
  return true;
}

bool updateTrackingFromMeasurement(const float measurementPose[3], float measurementYaw, unsigned long nowMs) {
  float dt = 0.02f;
  if (trackerLastPredictTime != 0 && nowMs > trackerLastPredictTime) {
    dt = (nowMs - trackerLastPredictTime) * 0.001f;
  }
  dt = clampFloat(dt, 0.01f, 0.20f);

  float predictedPose[3] = {
    FilteredPosition[0] + FilteredVelocity[0] * dt,
    FilteredPosition[1] + FilteredVelocity[1] * dt,
    FilteredPosition[2]
  };
  float predictedYaw = wrapAnglePi(FilteredYaw + FilteredYawRate * dt);

  float rx = measurementPose[0] - predictedPose[0];
  float ry = measurementPose[1] - predictedPose[1];
  float rz = measurementPose[2] - predictedPose[2];
  float yawResidual = wrapAnglePi(measurementYaw - predictedYaw);

  float xyGate = computeXYGate(dt);
  float yawGate = computeYawGate(dt);
  float residualDistance = sqrt(rx * rx + ry * ry);

  bool hardReject = residualDistance > (xyGate * TRACK_HARD_GATE_MULTIPLIER)
                 || fabs(yawResidual) > (yawGate * TRACK_HARD_GATE_MULTIPLIER);

  if (hardReject) {
    FilteredPosition[0] = predictedPose[0];
    FilteredPosition[1] = predictedPose[1];
    FilteredPosition[2] = predictedPose[2];
    FilteredYaw = predictedYaw;
    trackerLastPredictTime = nowMs;
    copyPose(FilteredPosition, Position);
    Yaw = FilteredYaw;
    poseFilterState = FILTER_PREDICT_ONLY;
    sequentialHardRejects++;
    return false;
  }

  if (residualDistance > xyGate && residualDistance > 1e-5f) {
    float scale = xyGate / residualDistance;
    rx *= scale;
    ry *= scale;
  }
  if (fabs(yawResidual) > yawGate) {
    yawResidual = (yawResidual > 0.0f) ? yawGate : -yawGate;
  }

  FilteredPosition[0] = predictedPose[0] + AB_ALPHA_XY * rx;
  FilteredPosition[1] = predictedPose[1] + AB_ALPHA_XY * ry;
  FilteredPosition[2] = predictedPose[2] + AB_ALPHA_Z * rz;
  FilteredVelocity[0] += (AB_BETA_XY / dt) * rx;
  FilteredVelocity[1] += (AB_BETA_XY / dt) * ry;
  FilteredYaw = wrapAnglePi(predictedYaw + AB_ALPHA_YAW * yawResidual);
  FilteredYawRate += (AB_BETA_YAW / dt) * yawResidual;

  clampTrackerMotion();

  trackerLastPredictTime = nowMs;
  copyPose(FilteredPosition, Position);
  Yaw = FilteredYaw;
  poseFilterState = FILTER_TRACKING;
  sequentialHardRejects = 0;
  return true;
}

bool updatePoseFilter(const float rawPose[3], float rawYaw) {
  unsigned long nowMs = millis();

  if (!isPoseInBounds(rawPose)) {
    sequentialHardRejects++;
    if (sequentialHardRejects >= MAX_SEQUENTIAL_HARD_REJECTS) {
      resetPoseFilter(FILTER_REACQUIRE);
      hasValidPositionData = false;
    }
    return false;
  }

  pushMeasurementSample(rawPose, rawYaw);
  float robustPose[3] = {0.0f, 0.0f, 0.0f};
  float robustYaw = 0.0f;
  getRobustMeasurement(robustPose, robustYaw);

  if (poseFilterState == FILTER_UNINITIALIZED) {
    resetPoseFilter(FILTER_REACQUIRE);
    hasValidPositionData = false;
  }

  if (poseFilterState == FILTER_REACQUIRE) {
    appendReacquireSample(robustPose, robustYaw);
    if (initializeFromReacquireSamples(nowMs)) {
      hasValidPositionData = true;
      return true;
    }
    return false;
  }

  if (updateTrackingFromMeasurement(robustPose, robustYaw, nowMs)) {
    hasValidPositionData = true;
    return true;
  }

  if (sequentialHardRejects >= MAX_SEQUENTIAL_HARD_REJECTS) {
    resetPoseFilter(FILTER_REACQUIRE);
    appendReacquireSample(robustPose, robustYaw);
    hasValidPositionData = false;
  }

  return false;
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

  unsigned long nowMs = millis();
  if (lastDataTime == 0) {
    hasValidPositionData = false;
    return;
  }

  unsigned long blindMs = nowMs - lastDataTime;
  if ((poseFilterState == FILTER_TRACKING || poseFilterState == FILTER_PREDICT_ONLY)
      && blindMs >= BLIND_PREDICT_START_MS
      && blindMs <= TRACK_RESET_TIMEOUT_MS) {
    predictTrackerTo(nowMs, true);
    poseFilterState = FILTER_PREDICT_ONLY;
  }

  if ((poseFilterState == FILTER_TRACKING || poseFilterState == FILTER_PREDICT_ONLY)
      && blindMs <= PREDICT_VALID_MS) {
    hasValidPositionData = true;
  } else if (blindMs > PREDICT_VALID_MS) {
    hasValidPositionData = false;
  }

  if (blindMs > TRACK_RESET_TIMEOUT_MS
      && (poseFilterState == FILTER_TRACKING || poseFilterState == FILTER_PREDICT_ONLY)) {
    resetPoseFilter(FILTER_REACQUIRE);
    hasValidPositionData = false;
    debugFilterLog("Pose filter blind timeout, entering reacquire");
  }

  if (blindMs > DATA_TIMEOUT) {
    hasValidPositionData = false;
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
