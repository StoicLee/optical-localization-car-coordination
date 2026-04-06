#include <SPI.h>
#include <esp32-hal-dac.h>
#include <Arduino.h>
#include <soc/gpio_struct.h>
#include "Dual_LED_library.h"
#include "AOA_Sampling.h"

float LED_spacing = 2.5;
float Inc_Vec1[3] = {1.616, 0.799, 4};//测量到的归一化入射向量1
float Inc_Vec2[3] = {0.116, -1.799, 4};//测量到的归一化入射向量2

float pos_u[3];//计算得到的用户坐标
float theta_u;//计算得到的方向角

void setup() {
  Serial.begin(115200);
  //disableCore1WDT();
  Serial.println("OK1!!");

  pinMode(AGC_DA_pin, OUTPUT);
  pinMode(M1_pin, OUTPUT);
  pinMode(M2_pin, OUTPUT);
  pinMode(M3_pin, OUTPUT);
  pinMode(M4_pin, OUTPUT);
  pinMode(IDC_EN_pin, OUTPUT);
  pinMode(CMP_EN, OUTPUT);
  pinMode(CS_pin, OUTPUT);

  digitalWrite(IDC_EN_pin, HIGH);
  Receive_Mode_Set(UART_MODE);

  pinMode(CS_pin, OUTPUT);
  digitalWrite(CS_pin, HIGH);

  SPI.begin();
  SPI.beginTransaction(SPISettings(60000000, MSBFIRST, SPI_MODE3));

  Serial.println("OK2!!");
}

void loop() {
  char OutputStr[256];//串口输出的字符串
  static bool AOA_Calculated[2] = {false, false};
  int Detected_Frame = Framehead_Detect(); // 0, 1 为id帧头，1x为命令帧： 11，12，13，14，10, 15 左，右，前，后，停, 解除控制
  static int Pos_Times = 0;

  //  if (Detected_Frame != -1)
  //  {
  //    Serial.print("Detected_Frame:");
  //    Serial.println(Detected_Frame);
  //  }
  //    while(1)
  //    {
  //      if(Serial.available())
  //      {
  //        Serial.write(Serial.read());
  //      }
  //    }


  if (AOA_Calculated[0] == true && AOA_Calculated[1] == true)
  {
    Dual_LED_Positioning(Inc_Vec1, Inc_Vec2, LED_spacing, pos_u, theta_u);//定位算法
    AOA_Calculated[0] = false;
    AOA_Calculated[1] = false;

    //    Serial.print("(");
    //    Serial.print(Inc_Vec1[0]);
    //    Serial.print(",");
    //    Serial.print(Inc_Vec1[1]);
    //    Serial.print(",");
    //    Serial.print(Inc_Vec1[2]);
    //    Serial.print(")");
    //    Serial.print("(");
    //    Serial.print(Inc_Vec2[0]);
    //    Serial.print(",");
    //    Serial.print(Inc_Vec2[1]);
    //    Serial.print(",");
    //    Serial.print(Inc_Vec2[2]);
    //    Serial.println(")");
    sprintf(OutputStr, "(%14f,%14f,%14f,%14f)\n", pos_u[0], pos_u[1], pos_u[2], theta_u);
    Serial.print(OutputStr);
    //Serial.println(Pos_Times++);
  }
  else if (Detected_Frame == 0 && !AOA_Calculated[0])//检测到0号LED帧头且0号AOA未知
  {
    Receive_Mode_Set(ADC_MODE);
    Update_AD_Value_abs_sum();//ADC采样
    Update_Inc_Vec_mea(Inc_Vec1);//入射向量计算
    while (!(Serial.read() == -1)); //串口FIFO清零
    Receive_Mode_Set(UART_MODE);
    AOA_Calculated[0] = true;

    //        Serial.print("AOA_Calculated:");
    //        Serial.print(AOA_Calculated[0]);
    //        Serial.print(',');
    //        Serial.println(AOA_Calculated[1]);
  }
  else if (Detected_Frame == 1 && !AOA_Calculated[1])//检测到1号LED帧头且1号AOA未知
  {
    Receive_Mode_Set(ADC_MODE);
    Update_AD_Value_abs_sum();//ADC采样
    Update_Inc_Vec_mea(Inc_Vec2);//入射向量计算
    while (!(Serial.read() == -1)); //串口FIFO清零
    Receive_Mode_Set(UART_MODE);
    AOA_Calculated[1] = true;

    //    Serial.print("AOA_Calculated:");
    //    Serial.print(AOA_Calculated[0]);
    //    Serial.print(',');
    //    Serial.println(AOA_Calculated[1]);
  }
  else if(Detected_Frame >= 10){
    Serial.print("move");
    if(Detected_Frame == 10){
      Serial.println("A");
    }
    else if(Detected_Frame == 11){
      Serial.println("B");
    }
    else if(Detected_Frame == 12){
      Serial.println("C");
    }
    else if(Detected_Frame == 13){
      Serial.println("D");
    }
    else if(Detected_Frame == 14){
      Serial.println("E");
    }
    else if(Detected_Frame == 15){
      Serial.println("F");
    }
  }
    
}
