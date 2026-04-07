#include <BluetoothSerial.h>
#include <Arduino.h>
#include <math.h>
#include <algorithm>
#include<HardwareSerial.h>
#include<strings.h>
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

char lastSpecialChar = '\0'; // 存储接收到的特殊字符

bool hasValidPositionData = false;  // 标记是否收到有效位置数据
unsigned long lastDataTime = 0;     // 记录最后一次收到数据的时间
const unsigned long DATA_TIMEOUT = 1000; // 数据超时时间(ms)

// 小车参数
float car_speed = 100;        // 速度百分比
float LR_Speed_Gain = 1;   // 左右轮速度比

// 导航参数
float Destination[3] = {0, 0, 0};  // 目标位置
float Target_Yaw = 1.55;           // 目标朝向
float Position[3];                 // 当前位置
float Yaw;                         // 当前朝向
float delta;

float RawPosition[3] = {0, 0, 0};
float RawYaw = 0.0;
float FilteredPosition[3] = {0, 0, 0};
float FilteredYaw = 0.0;
bool poseFilterInitialized = false;
float LastRawPosition[3] = {0, 0, 0};
bool hasLastRawPosition = false;
const int ROBUST_HISTORY_SIZE = 3;
float AcceptedPoseHistory[ROBUST_HISTORY_SIZE][3];
int acceptedPoseCount = 0;
int acceptedPoseIndex = 0;

// 控制参数
const float Step_Interval = 100;    // 每步前进时间(ms)
const float Angle_Interval = 30;    // 每次转向时间(ms)
const float Distance_Tolerance = 0.10;  // 距离容差
const float Angle_Tolerance = 0.2;      // 角度容差
const float Yaw_Tolerance = 0.2;        // 朝向容差

const float FILTER_ALPHA_XY = 0.70;
const float FILTER_ALPHA_Z = 0.60;
const float FILTER_ALPHA_YAW = 0.35;
const float XY_HARD_LIMIT = 1.35;
const float XY_OUTLIER_REJECT_DIST = 0.55;
const float YAW_CLAMP_POSITION_WINDOW = 0.05;
const float YAW_STEP_CLAMP = 0.25;

// 工作模式
enum OperationMode {
  MODE_NAVIGATION,  // 自动导航模式
  MODE_BLUETOOTH    // 蓝牙控制模式
};
OperationMode currentMode = MODE_NAVIGATION;  // 默认模式

// 导航状态机
enum Moving_Stage {
  ORIENT, GO_STRAIGHT, YAW_ADJUST, STOP
};
Moving_Stage Stage = ORIENT;
BluetoothSerial SerialBT;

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

float planarDistance(const float poseA[3], const float poseB[3]) {
  float dx = poseA[0] - poseB[0];
  float dy = poseA[1] - poseB[1];
  return sqrt(dx * dx + dy * dy);
}

float median3(float a, float b, float c) {
  if (a > b) std::swap(a, b);
  if (b > c) std::swap(b, c);
  if (a > b) std::swap(a, b);
  return b;
}

void appendAcceptedPose(const float pose[3]) {
  for (int i = 0; i < 3; ++i) {
    AcceptedPoseHistory[acceptedPoseIndex][i] = pose[i];
  }
  acceptedPoseIndex = (acceptedPoseIndex + 1) % ROBUST_HISTORY_SIZE;
  if (acceptedPoseCount < ROBUST_HISTORY_SIZE) {
    acceptedPoseCount++;
  }
}

float robustPoseComponent(int component) {
  if (acceptedPoseCount <= 0) {
    return RawPosition[component];
  }
  if (acceptedPoseCount == 1) {
    return AcceptedPoseHistory[0][component];
  }
  if (acceptedPoseCount == 2) {
    return 0.5f * (AcceptedPoseHistory[0][component] + AcceptedPoseHistory[1][component]);
  }
  return median3(
    AcceptedPoseHistory[0][component],
    AcceptedPoseHistory[1][component],
    AcceptedPoseHistory[2][component]
  );
}

bool shouldRejectRawPose(const float rawPose[3]) {
  if (abs(rawPose[0]) > XY_HARD_LIMIT || abs(rawPose[1]) > XY_HARD_LIMIT) {
    return true;
  }
  if (!poseFilterInitialized) {
    return false;
  }
  return planarDistance(rawPose, FilteredPosition) > XY_OUTLIER_REJECT_DIST;
}

void applyPoseFilter(const float inputPose[3], float inputYaw) {
  if (!poseFilterInitialized) {
    for (int i = 0; i < 3; ++i) {
      FilteredPosition[i] = inputPose[i];
    }
    FilteredYaw = inputYaw;
    poseFilterInitialized = true;
  } else {
    FilteredPosition[0] = FILTER_ALPHA_XY * inputPose[0] + (1.0f - FILTER_ALPHA_XY) * FilteredPosition[0];
    FilteredPosition[1] = FILTER_ALPHA_XY * inputPose[1] + (1.0f - FILTER_ALPHA_XY) * FilteredPosition[1];
    FilteredPosition[2] = FILTER_ALPHA_Z * inputPose[2] + (1.0f - FILTER_ALPHA_Z) * FilteredPosition[2];

    float yawTarget = inputYaw;
    if (hasLastRawPosition) {
      float dx = inputPose[0] - LastRawPosition[0];
      float dy = inputPose[1] - LastRawPosition[1];
      float xyStep = sqrt(dx * dx + dy * dy);
      float yawStep = wrapAnglePi(inputYaw - FilteredYaw);
      if (xyStep < YAW_CLAMP_POSITION_WINDOW) {
        yawStep = clampFloat(yawStep, -YAW_STEP_CLAMP, YAW_STEP_CLAMP);
        yawTarget = wrapAnglePi(FilteredYaw + yawStep);
      }
    }
    FilteredYaw = lowPassAngle(FilteredYaw, yawTarget, FILTER_ALPHA_YAW);
  }

  for (int i = 0; i < 3; ++i) {
    LastRawPosition[i] = inputPose[i];
    Position[i] = FilteredPosition[i];
  }
  hasLastRawPosition = true;
  Yaw = FilteredYaw;
}

void setup() {
  // 初始化引脚
  pinMode(LED_pin, OUTPUT);
  pinMode(car_pin1, OUTPUT);
  pinMode(car_pin2, OUTPUT);
  pinMode(car_pin3, OUTPUT);
  pinMode(car_pin4, OUTPUT);
  //初始化PWM
  ledcSetup(pwm_channel_L1, 5000, 8);
  ledcSetup(pwm_channel_L2, 5000, 8);
  ledcSetup(pwm_channel_R1, 5000, 8);
  ledcSetup(pwm_channel_R2, 5000, 8);
  
  ledcAttachPin(car_pin1, pwm_channel_L1);
  ledcAttachPin(car_pin2, pwm_channel_L2);
  ledcAttachPin(car_pin3, pwm_channel_R1);
  ledcAttachPin(car_pin4, pwm_channel_R2);
  
  // 初始化串口
  //Serial.begin(115200);
  myport.begin(115200,SERIAL_8N1,1,25);
  SerialBT.begin("ESP32-Navigator");
  
  delay(2000); // 等待初始化完成
  myport.println("System Ready");
  hasValidPositionData = false;  // 初始化为没有有效数据
  lastDataTime = 0;
}

void loop() {
  // 检查蓝牙命令（非阻塞方式）
  checkBluetooth();

  // 无论当前模式如何，都持续更新定位和数据有效位
  Update_Position();
  
  // 根据当前模式执行相应操作
  if(currentMode == MODE_NAVIGATION) {
    GoTo(Destination, Target_Yaw);  // 执行导航
  }
  // 蓝牙模式不需要额外处理，命令已在checkBluetooth()中处理
  
  delay(10); // 防止看门狗触发
}

void checkBluetooth() {
  if (SerialBT.available()) {
    char cmd = SerialBT.read();
    myport.print("Received BT Command: ");
    myport.println(cmd);
    
    if(cmd == 'H') {
      // 切换回导航模式
      currentMode = MODE_NAVIGATION;
      SerialBT.println("Switched to NAVIGATION mode");
      halt(); // 停止当前运动
      Stage = ORIENT;
      return;
    }
    else {
      // 进入蓝牙控制模式
      currentMode = MODE_BLUETOOTH;
      HandleBluetoothCommand(cmd);
    }
  }
}

void HandleBluetoothCommand(char cmd) {
  digitalWrite(LED_pin, HIGH); // 蓝牙控制时亮灯
  
  switch(cmd) {
    case 'F': // 前进
      forward(car_speed);
      SerialBT.println("Moving FORWARD");
      break;
    case 'B': // 后退
      back(car_speed);
      SerialBT.println("Moving BACKWARD");
      break;
    case 'L': // 左转
      left(car_speed);
      SerialBT.println("Turning LEFT");
      break;
    case 'R': // 右转
      right(car_speed);
      SerialBT.println("Turning RIGHT");
      break;
    case 'S': // 停止
      halt();
      SerialBT.println("STOPPED");
      break;
    case '1': // 加速
      car_speed = min(100.0f, car_speed + 10.0f);
      SerialBT.print("Speed+: ");
      SerialBT.println(car_speed);
      break;
    case '2': // 减速
      car_speed = max(0.0f, car_speed - 10.0f);
      SerialBT.print("Speed-: ");
      SerialBT.println(car_speed);
      break;
    case '3': //修改目的坐标
      Destination[0]=1;
      Destination[1]=1;
      halt();
      currentMode = MODE_NAVIGATION;
      Stage = ORIENT; // 重置导航状态
      SerialBT.println("Destination updated, switching to NAVIGATION mode");
      break;
    case '4': //修改目的坐标
      Destination[0]=-1;
      Destination[1]=1;
      halt();
      currentMode = MODE_NAVIGATION;
      Stage = ORIENT; // 重置导航状态
      SerialBT.println("Destination updated, switching to NAVIGATION mode");
      break;
    case '5': //修改目的坐标
      Destination[0]=-1;
      Destination[1]=-1;
      halt();
      currentMode = MODE_NAVIGATION;
      Stage = ORIENT; // 重置导航状态
      SerialBT.println("Destination updated, switching to NAVIGATION mode");
      break;
    case '6': //修改目的坐标
      Destination[0]=1;
      Destination[1]=-1;
      halt();
      currentMode = MODE_NAVIGATION;
      Stage = ORIENT; // 重置导航状态
      SerialBT.println("Destination updated, switching to NAVIGATION mode");
      break;
    case '7': //修改目的坐标
      Destination[0]=0;
      Destination[1]=0;
      halt();
      currentMode = MODE_NAVIGATION;
      Stage = ORIENT; // 重置导航状态
      SerialBT.println("Destination updated, switching to NAVIGATION mode");
      break;
    default:
      SerialBT.println("Unknown command");
      break;
  }
  
  digitalWrite(LED_pin, LOW);
}

void Update_Position() {
  static String buffer = "";  // 累积串口数据
  
  while (myport.available()) {
    char c = myport.read();
    
    if (c == '\n') {  // 检测到行结束符
      // 检查是否是特殊字符行（A/B/C/D）
      if (isSpecialCommand(buffer)) {
        handleSpecialCommand(buffer);  // 处理特殊字符
      }
      // 否则检查是否是正常数据行
      else if (isValidDataLine(buffer)) {
        if (processPositionData(buffer)) {
          hasValidPositionData = true;  // 标记已收到有效数据
          lastDataTime = millis();      // 更新最后收到有效数据的时间
        }
      } 
      // 如果都不是，可能是错误数据
      else {
        SerialBT.print("未知数据或格式错误: ");
        SerialBT.println(buffer);
      }
      buffer = "";  // 清空缓冲区
    } 
    else if (c != '\r') {  // 忽略回车符
      buffer += c;
    }
  }

  // 检查数据是否超时
  if (millis() - lastDataTime > DATA_TIMEOUT) {
    hasValidPositionData = false;
  }
}

// 检查是否是特殊字符行（A/B/C/D）
bool isSpecialCommand(String &line) {
  line.trim();  // 去除前后空格
  return (line == "A" || line == "B" || line == "C" || line == "D");
}

// 处理特殊字符（可自定义操作）
void handleSpecialCommand(const String &cmd) {
  SerialBT.print("收到特殊指令: ");
  SerialBT.println(cmd);
  
  if (cmd == "A") {
    SerialBT.println("执行A操作");
    Destination[0]=0.8;     //执行操作
    Destination[1]=0.8;
    halt();
    currentMode = MODE_NAVIGATION;
    Stage = ORIENT; // 重置导航状态
    SerialBT.println("Destination updated, switching to NAVIGATION mode");
  } 
  else if (cmd == "B") {
    SerialBT.println("执行B操作");
    Destination[0]=-0.8;     //执行操作
    Destination[1]=0.8;
    halt();
    currentMode = MODE_NAVIGATION;
    Stage = ORIENT; // 重置导航状态
    SerialBT.println("Destination updated, switching to NAVIGATION mode");
  } 
  else if (cmd == "C") {
    SerialBT.println("执行C操作");
    Destination[0]=0.8;     //执行操作
    Destination[1]=-0.8;
    halt();
    currentMode = MODE_NAVIGATION;
    Stage = ORIENT; // 重置导航状态
    SerialBT.println("Destination updated, switching to NAVIGATION mode");
  } 
  else if (cmd == "D") {
    SerialBT.println("执行D操作");
    Destination[0]=-0.8;     //执行操作
    Destination[1]=-0.8;
    halt();
    currentMode = MODE_NAVIGATION;
    Stage = ORIENT; // 重置导航状态
    SerialBT.println("Destination updated, switching to NAVIGATION mode");
  }
}

// 检查是否是正常数据行（(x,y,z,yaw)）
bool isValidDataLine(const String &line) {
  // 1. 必须以 '(' 开头，')' 结尾
  if (!line.startsWith("(") || !line.endsWith(")")) {
    return false;
  }
  
  // 2. 移除括号，检查逗号数量
  String content = line.substring(1, line.length() - 1);
  int commaCount = 0;
  for (int i = 0; i < content.length(); i++) {
    if (content[i] == ',') commaCount++;
  }
  if (commaCount != 3) {  // x,y,z,yaw 应有 3 个逗号
    return false;
  }
  
  // 3. 检查剩余字符是否都是数字、小数点、负号或空格
  for (int i = 0; i < content.length(); i++) {
    char c = content[i];
    if (!(isdigit(c) || c == '.' || c == '-' || c == ' ' || c == ',')) {
      return false;  // 发现非法字符
    }
  }
  
  return true;  // 数据格式正确
}

// 解析正常数据行：参考 d621f50 的轻滤波链路
bool processPositionData(const String &data) {
  String content = data.substring(1, data.length() - 1);  // 去掉括号
  
  int comma1 = content.indexOf(',');
  int comma2 = content.indexOf(',', comma1 + 1);
  int comma3 = content.indexOf(',', comma2 + 1);
  
  float parsedPose[3];
  parsedPose[0] = content.substring(0, comma1).toFloat();
  parsedPose[1] = content.substring(comma1 + 1, comma2).toFloat();
  parsedPose[2] = content.substring(comma2 + 1, comma3).toFloat();
  float parsedYaw = Yaw_mapping(content.substring(comma3 + 1).toFloat());

  if (shouldRejectRawPose(parsedPose)) {
    if (poseFilterInitialized) {
      SerialBT.print('(');
      SerialBT.print(Position[0]);
      SerialBT.print(',');
      SerialBT.print(Position[1]);
      SerialBT.print(',');
      SerialBT.print(Position[2]);
      SerialBT.println(')');
      SerialBT.println(Yaw);
    }
    return false;
  }

  for (int i = 0; i < 3; ++i) {
    RawPosition[i] = parsedPose[i];
  }
  RawYaw = parsedYaw;

  appendAcceptedPose(parsedPose);
  float robustPose[3];
  robustPose[0] = robustPoseComponent(0);
  robustPose[1] = robustPoseComponent(1);
  robustPose[2] = robustPoseComponent(2);

  applyPoseFilter(robustPose, parsedYaw);

  
  SerialBT.print('(');
  SerialBT.print(Position[0]);
  SerialBT.print(',');
  SerialBT.print(Position[1]);
  SerialBT.print(',');
  SerialBT.print(Position[2]);
  SerialBT.println(')');
  SerialBT.println(Yaw);

  return true;
}

float Yaw_mapping(float Yaw) {
  return wrapAnglePi(-Yaw);
}

void GoTo(float Destination[3], float Target_Yaw) {
  // 如果没有有效数据，则停止并返回
  if (!hasValidPositionData) {
    halt();
    SerialBT.println("等待有效定位数据...");
    return;
  }

  float Vector2Des[3], Target_Distance, Angle2Target;
  //static Moving_Stage Stage = ORIENT;

  // 计算目标向量
  Vector2Des[0] = Destination[0] - Position[0];
  Vector2Des[1] = Destination[1] - Position[1];
  Target_Distance = sqrt(Vector2Des[0]*Vector2Des[0] + Vector2Des[1]*Vector2Des[1]);
  Angle2Target = atan2(Vector2Des[1], Vector2Des[0]);
  // SerialBT.println(Yaw-Angle2Target);

  float angle_diff=Min_Angle_Diff(Yaw, Angle2Target);
  switch(Stage) {
    case ORIENT:
      if (abs(angle_diff) >= Angle_Tolerance) {
        // 持续转向直到朝向正确
        if (angle_diff > 0) {
          left(car_speed ); // 低速转向
        } else {
          right(car_speed );
        }
      } else {
        halt();
        Stage = GO_STRAIGHT;
        //Stage = STOP;
      }
      break;
      
    case GO_STRAIGHT:
      if (Target_Distance < Distance_Tolerance) {
        Stage = YAW_ADJUST;
      } else {
        // 直行时持续检查朝向
        angle_diff = Min_Angle_Diff(Yaw, Angle2Target);
        if (abs(angle_diff) > Angle_Tolerance) {
          Stage = ORIENT; // 重新进入转向状态
        } else {
          forward(car_speed);
        }
      }
      break;
      
    case YAW_ADJUST:
      if (abs(Min_Angle_Diff(Yaw, Target_Yaw)) >= Yaw_Tolerance) {
        if (Min_Angle_Diff(Yaw, Target_Yaw) > 0) {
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

float Min_Angle_Diff(float Angle, float Angle_Target) {
  float diff = Angle_Target - Angle;
  // 将角度差归一化到[-π, π]
  while(diff > PI) diff -= 2*PI;
  while(diff < -PI) diff += 2*PI;
  return diff;
}

void left(float velocity) {
  int F_speed = int(1.55 * 0.4*velocity);
  int T_speed = int(1.55 * 0.4*velocity);
  ledcWrite(pwm_channel_R2, 0);//前进
  ledcWrite(pwm_channel_R1, T_speed);
    ledcWrite(pwm_channel_L2, T_speed);
  ledcWrite(pwm_channel_L1, 0);
}

void right(float velocity) {
  int F_speed = int(1.55 * 0.4*velocity);
  int T_speed = int(1.55 * 0.4*velocity);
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
  // 所有PWM输出0
  ledcWrite(pwm_channel_L1, 0);
  ledcWrite(pwm_channel_L2, 0);
  ledcWrite(pwm_channel_R1, 0);
  ledcWrite(pwm_channel_R2, 0);
}
