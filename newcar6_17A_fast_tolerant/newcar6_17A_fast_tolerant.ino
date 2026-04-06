#include <BluetoothSerial.h>
#include <Arduino.h>
#include <math.h>
#include <algorithm>
#include <HardwareSerial.h>
#include <strings.h>

HardwareSerial myport(0);

// Pin definitions
const int LED_pin = 7;
const int car_pin1 = 5;
const int car_pin2 = 20;
const int car_pin3 = 19;
const int car_pin4 = 22;

// PWM channel definitions
const int pwm_channel_L1 = 0;
const int pwm_channel_L2 = 1;
const int pwm_channel_R1 = 2;
const int pwm_channel_R2 = 3;

char lastSpecialChar = '\0';

bool hasValidPositionData = false;
unsigned long lastDataTime = 0;
const unsigned long DATA_TIMEOUT = 1000;
const unsigned long NO_POSITION_REPORT_INTERVAL_MS = 400;

// Car parameters
float car_speed = 100;
float LR_Speed_Gain = 1;

// Navigation parameters
float Destination[3] = {0, 0, 0};
float Target_Yaw = 1.55;
float Position[3] = {0, 0, 0};
float Yaw = 0.0f;
float delta;

// Raw and lightly filtered pose
float RawPosition[3] = {0, 0, 0};
float RawYaw = 0.0f;
float FilteredPosition[3] = {0, 0, 0};
float FilteredYaw = 0.0f;
float LastRawPosition[3] = {0, 0, 0};
bool poseFilterInitialized = false;
bool hasLastRawPosition = false;

// Control parameters
const float Step_Interval = 100;
const float Angle_Interval = 30;
const float Distance_Tolerance = 0.10f;
const float Angle_Tolerance = 0.2f;
const float Yaw_Tolerance = 0.2f;

// Fast tolerant filter parameters
const float FILTER_ALPHA_XY = 0.70f;
const float FILTER_ALPHA_Z = 0.60f;
const float FILTER_ALPHA_YAW = 0.35f;
const float YAW_CLAMP_POSITION_WINDOW = 0.05f;
const float YAW_STEP_CLAMP = 0.25f;

// Navigation tuning
const bool ENABLE_FINAL_YAW_ADJUST = false;
const float ORIENT_EXIT_TOLERANCE = 0.30f;
const float GO_REENTER_ORIENT_TOLERANCE = 0.55f;
const unsigned long GO_STRAIGHT_MIN_HOLD_MS = 350;
const float ORIENT_TURN_SPEED_SCALE = 1.00f;
const float MIN_ORIENT_TURN_SPEED = 85.0f;
const float HEADING_KP = 18.0f;
const float TURN_BIAS_LIMIT_RATIO = 0.18f;

// Work mode
enum OperationMode {
  MODE_NAVIGATION,
  MODE_BLUETOOTH
};
OperationMode currentMode = MODE_NAVIGATION;

// Navigation stage machine
enum Moving_Stage {
  ORIENT, GO_STRAIGHT, YAW_ADJUST, STOP
};
Moving_Stage Stage = ORIENT;

BluetoothSerial SerialBT;
unsigned long stageEnterTime = 0;
unsigned long lastNoPositionReportTime = 0;

float clampFloat(float value, float minValue, float maxValue) {
  if (value < minValue) return minValue;
  if (value > maxValue) return maxValue;
  return value;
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

float lowPassAngle(float currentAngle, float targetAngle, float alpha) {
  float diff = wrapAnglePi(targetAngle - currentAngle);
  return wrapAnglePi(currentAngle + alpha * diff);
}

float effectiveOrientSpeed() {
  return max(car_speed * ORIENT_TURN_SPEED_SCALE, MIN_ORIENT_TURN_SPEED);
}

void setStage(Moving_Stage newStage) {
  Stage = newStage;
  stageEnterTime = millis();
}

void applyPoseFilter() {
  if (!poseFilterInitialized) {
    for (int i = 0; i < 3; ++i) {
      FilteredPosition[i] = RawPosition[i];
    }
    FilteredYaw = RawYaw;
    poseFilterInitialized = true;
  } else {
    FilteredPosition[0] = FILTER_ALPHA_XY * RawPosition[0] + (1.0f - FILTER_ALPHA_XY) * FilteredPosition[0];
    FilteredPosition[1] = FILTER_ALPHA_XY * RawPosition[1] + (1.0f - FILTER_ALPHA_XY) * FilteredPosition[1];
    FilteredPosition[2] = FILTER_ALPHA_Z * RawPosition[2] + (1.0f - FILTER_ALPHA_Z) * FilteredPosition[2];

    float yawTarget = RawYaw;
    if (hasLastRawPosition) {
      float dx = RawPosition[0] - LastRawPosition[0];
      float dy = RawPosition[1] - LastRawPosition[1];
      float xyStep = sqrtf(dx * dx + dy * dy);
      float yawStep = wrapAnglePi(RawYaw - FilteredYaw);
      if (xyStep < YAW_CLAMP_POSITION_WINDOW) {
        yawStep = clampFloat(yawStep, -YAW_STEP_CLAMP, YAW_STEP_CLAMP);
        yawTarget = wrapAnglePi(FilteredYaw + yawStep);
      }
    }
    FilteredYaw = lowPassAngle(FilteredYaw, yawTarget, FILTER_ALPHA_YAW);
  }

  for (int i = 0; i < 3; ++i) {
    LastRawPosition[i] = RawPosition[i];
  }
  hasLastRawPosition = true;

  for (int i = 0; i < 3; ++i) {
    Position[i] = FilteredPosition[i];
  }
  Yaw = FilteredYaw;
}

void writeForwardWheelPwm(float leftVelocity, float rightVelocity) {
  float leftClamped = clampFloat(leftVelocity, 0.0f, 100.0f);
  float rightClamped = clampFloat(rightVelocity, 0.0f, 100.0f);

  int leftPwm = int(2.55f * leftClamped * LR_Speed_Gain);
  int rightPwm = int(2.55f * rightClamped);

  ledcWrite(pwm_channel_R2, rightPwm);
  ledcWrite(pwm_channel_R1, 0);
  ledcWrite(pwm_channel_L2, leftPwm);
  ledcWrite(pwm_channel_L1, 0);
}

void forwardWithBias(float baseVelocity, float turnBias) {
  float biasLimit = baseVelocity * TURN_BIAS_LIMIT_RATIO;
  float clampedBias = clampFloat(turnBias, -biasLimit, biasLimit);
  float leftVelocity = clampFloat(baseVelocity - clampedBias, 0.0f, 100.0f);
  float rightVelocity = clampFloat(baseVelocity + clampedBias, 0.0f, 100.0f);
  writeForwardWheelPwm(leftVelocity, rightVelocity);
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
  stageEnterTime = millis();
  lastNoPositionReportTime = 0;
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
      Destination[0] = 1;
      Destination[1] = 1;
      halt();
      currentMode = MODE_NAVIGATION;
      setStage(ORIENT);
      SerialBT.println("Destination updated, switching to NAVIGATION mode");
      break;
    case '4':
      Destination[0] = -1;
      Destination[1] = 1;
      halt();
      currentMode = MODE_NAVIGATION;
      setStage(ORIENT);
      SerialBT.println("Destination updated, switching to NAVIGATION mode");
      break;
    case '5':
      Destination[0] = -1;
      Destination[1] = -1;
      halt();
      currentMode = MODE_NAVIGATION;
      setStage(ORIENT);
      SerialBT.println("Destination updated, switching to NAVIGATION mode");
      break;
    case '6':
      Destination[0] = 1;
      Destination[1] = -1;
      halt();
      currentMode = MODE_NAVIGATION;
      setStage(ORIENT);
      SerialBT.println("Destination updated, switching to NAVIGATION mode");
      break;
    case '7':
      Destination[0] = 0;
      Destination[1] = 0;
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
        hasValidPositionData = true;
        lastDataTime = millis();
      } else {
        SerialBT.print("未知数据或格式错误: ");
        SerialBT.println(buffer);
      }
      buffer = "";
    } else if (c != '\r') {
      buffer += c;
    }
  }

  if (millis() - lastDataTime > DATA_TIMEOUT) {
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
    if (content[i] == ',') commaCount++;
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
  String content = data.substring(1, data.length() - 1);

  int comma1 = content.indexOf(',');
  int comma2 = content.indexOf(',', comma1 + 1);
  int comma3 = content.indexOf(',', comma2 + 1);

  RawPosition[0] = content.substring(0, comma1).toFloat();
  RawPosition[1] = content.substring(comma1 + 1, comma2).toFloat();
  RawPosition[2] = content.substring(comma2 + 1, comma3).toFloat();
  RawYaw = Yaw_mapping(content.substring(comma3 + 1).toFloat());

  applyPoseFilter();

  SerialBT.print('(');
  SerialBT.print(Position[0]);
  SerialBT.print(',');
  SerialBT.print(Position[1]);
  SerialBT.print(',');
  SerialBT.print(Position[2]);
  SerialBT.println(')');
  SerialBT.println(Yaw);
}

float Yaw_mapping(float yawValue) {
  return wrapAnglePi(-yawValue);
}

void GoTo(float destination[3], float targetYaw) {
  if (!hasValidPositionData) {
    halt();
    if (millis() - lastNoPositionReportTime >= NO_POSITION_REPORT_INTERVAL_MS) {
      SerialBT.println("等待有效定位数据...");
      lastNoPositionReportTime = millis();
    }
    return;
  }

  float vectorToDestination[3];
  vectorToDestination[0] = destination[0] - Position[0];
  vectorToDestination[1] = destination[1] - Position[1];

  float targetDistance = sqrtf(vectorToDestination[0] * vectorToDestination[0] +
                               vectorToDestination[1] * vectorToDestination[1]);
  float angleToTarget = atan2f(vectorToDestination[1], vectorToDestination[0]);
  float angleDiff = Min_Angle_Diff(Yaw, angleToTarget);

  switch (Stage) {
    case ORIENT:
      if (targetDistance < Distance_Tolerance) {
        halt();
        setStage(STOP);
      } else if (fabs(angleDiff) >= ORIENT_EXIT_TOLERANCE) {
        float orientSpeed = effectiveOrientSpeed();
        if (angleDiff > 0) {
          left(orientSpeed);
        } else {
          right(orientSpeed);
        }
      } else {
        halt();
        setStage(GO_STRAIGHT);
      }
      break;

    case GO_STRAIGHT: {
      if (targetDistance < Distance_Tolerance) {
        if (ENABLE_FINAL_YAW_ADJUST) {
          halt();
          setStage(YAW_ADJUST);
        } else {
          halt();
          setStage(STOP);
        }
      } else if (fabs(angleDiff) > GO_REENTER_ORIENT_TOLERANCE &&
                 (millis() - stageEnterTime) >= GO_STRAIGHT_MIN_HOLD_MS) {
        halt();
        setStage(ORIENT);
      } else if (fabs(angleDiff) <= ORIENT_EXIT_TOLERANCE) {
        forward(car_speed);
      } else {
        float turnBias = HEADING_KP * angleDiff;
        forwardWithBias(car_speed, turnBias);
      }
      break;
    }

    case YAW_ADJUST:
      if (fabs(Min_Angle_Diff(Yaw, targetYaw)) >= Yaw_Tolerance) {
        float yawDiff = Min_Angle_Diff(Yaw, targetYaw);
        float orientSpeed = effectiveOrientSpeed();
        if (yawDiff > 0) {
          left(orientSpeed);
        } else {
          right(orientSpeed);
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
  return wrapAnglePi(angleTarget - angle);
}

void left(float velocity) {
  int turnPwm = int(1.55f * 0.4f * velocity);
  ledcWrite(pwm_channel_R2, 0);
  ledcWrite(pwm_channel_R1, turnPwm);
  ledcWrite(pwm_channel_L2, turnPwm);
  ledcWrite(pwm_channel_L1, 0);
}

void right(float velocity) {
  int turnPwm = int(1.55f * 0.4f * velocity);
  ledcWrite(pwm_channel_R2, turnPwm);
  ledcWrite(pwm_channel_R1, 0);
  ledcWrite(pwm_channel_L2, 0);
  ledcWrite(pwm_channel_L1, turnPwm);
}

void back(float velocity) {
  int pwmValue = int(2.55f * velocity);
  ledcWrite(pwm_channel_R2, 0);
  ledcWrite(pwm_channel_R1, pwmValue);
  ledcWrite(pwm_channel_L2, 0);
  ledcWrite(pwm_channel_L1, pwmValue);
}

void forward(float velocity) {
  int pwmValue = int(2.55f * velocity);
  ledcWrite(pwm_channel_R2, pwmValue);
  ledcWrite(pwm_channel_R1, 0);
  ledcWrite(pwm_channel_L2, pwmValue);
  ledcWrite(pwm_channel_L1, 0);
}

void halt() {
  ledcWrite(pwm_channel_L1, 0);
  ledcWrite(pwm_channel_L2, 0);
  ledcWrite(pwm_channel_R1, 0);
  ledcWrite(pwm_channel_R2, 0);
}
