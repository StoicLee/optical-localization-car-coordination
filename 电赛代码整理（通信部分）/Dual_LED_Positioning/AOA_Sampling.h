const int M1_pin = 2;
const int M2_pin = 4;
const int M3_pin = 27;
const int M4_pin = 21;

const int IDC_EN_pin = 32;
const int DETO = 36;
const int CMP_EN = 33;
const int CS_pin = 5;
const int AGC_DA_pin = 25;

const int SWITCH1_EN_pin =  32;
const int SWITCH2_EN_pin =  26;
const int SWITCH3_EN_pin =  21;
const int SWITCH4_EN_pin =  33;

#define Ave_length 768
#define Filter_length 3

#define START_CHAR 'S'
#define ID_STR_0 "33"
#define ID_STR_1 "55"
#define CM_L "11"
#define CM_R  "22"
#define CM_F  "66"
#define CM_B  "77"
#define CM_S  "44"
#define CM_O  "00"
#define ID_STR_LENGTH 2 //ID_STR_0和ID_STR_1的长度

#define Max_AD_Value_abs_sum 2000
#define Min_AD_Value_abs_sum 1000
#define AGC_STEP 1
#define MAX_GAIN 110
#define MIN_GAIN 60
#define AGC_Over_Count 50

int UART_GAIN = MAX_GAIN;
int ADC_GAIN = MAX_GAIN;


//const int Psuedo_V_PD[3][4] = {{-8837,  41212,  -27887,  -4861}, { -37912,  -11058,  10572, 39278},  {1938, 2935, 2346, 3120}};//6号
//const int Psuedo_V_PD[3][4] = {{1767,  14324,  -16840,  682}, { -13498,  -1133,  -1148,  16457},  {2991, 2299, 3149, 2222}};//5号
//const int Psuedo_V_PD[3][4] = {{2643,  17982,  -19010,  -1784}, { -17981,  2104,  1765,  14854},  {3043, 2786, 2529, 2477}};//4号
//const int Psuedo_V_PD[3][4] = {{4013,  13789,  -16554,  -967}, { -14835,  1808,  -777,  14350},  {2691, 2232, 3281, 2677}};//3号
//const int Psuedo_V_PD[3][4] = {{-3930,  18733,  -16018,  2122}, { -19757,  3993,  -189, 17121},  {3175, 2238, 3000, 2471}};//2号
const int Psuedo_V_PD[3][4] = {{2112,  16690,  -20349,  732}, { -20210,  2538,  -2457, 21479},  {3318, 2799, 2450, 2210}};//1号



long AD_Value_abs_sum_1 = 0;
long AD_Value_abs_sum_2 = 0;
long AD_Value_abs_sum_3 = 0;
long AD_Value_abs_sum_4 = 0;

enum RECV_MODE {UART_MODE, ADC_MODE};

int AGC_Gain_Select()
{
  static int Optimized_GAIN = MAX_GAIN;
  static int AGC_Over_times = 0;//用来记录样本超出范围了几次
  int max_AD_Value_abs_sum;
  max_AD_Value_abs_sum = max(max(AD_Value_abs_sum_1, AD_Value_abs_sum_2), max(AD_Value_abs_sum_3, AD_Value_abs_sum_4));
  if (max_AD_Value_abs_sum > Max_AD_Value_abs_sum && Optimized_GAIN > MIN_GAIN)
    AGC_Over_times = AGC_Over_times + 5;
  else if (max_AD_Value_abs_sum < Min_AD_Value_abs_sum && Optimized_GAIN < MAX_GAIN)
    AGC_Over_times = AGC_Over_times - 5;
  else
  {
    AGC_Over_times = AGC_Over_times - AGC_Over_times / 8;
  }

  if (AGC_Over_times > AGC_Over_Count)
  {
    Optimized_GAIN = Optimized_GAIN - AGC_STEP;
    AGC_Over_times = 0;
  }
  else if (AGC_Over_times < -AGC_Over_Count)
  {
    Optimized_GAIN = Optimized_GAIN + AGC_STEP;
    AGC_Over_times = 0;
  }


  return Optimized_GAIN;
}

void SWITCH_Enable(int index)
{
  switch (index)
  {
    case 0:
      digitalWrite(M1_pin, LOW);
      digitalWrite(M2_pin, LOW);
      digitalWrite(M3_pin, LOW);
      digitalWrite(M4_pin, LOW);
      break;
    case 1:
      digitalWrite(M1_pin, HIGH);
      digitalWrite(M2_pin, LOW);
      digitalWrite(M3_pin, LOW);
      digitalWrite(M4_pin, LOW);
      break;
    case 2:
      digitalWrite(M1_pin, LOW);
      digitalWrite(M2_pin, HIGH);
      digitalWrite(M3_pin, LOW);
      digitalWrite(M4_pin, LOW);
      break;
    case 3:
      digitalWrite(M1_pin, LOW);
      digitalWrite(M2_pin, LOW);
      digitalWrite(M3_pin, HIGH);
      digitalWrite(M4_pin, LOW);
      break;
    case 4:
      digitalWrite(M1_pin, LOW);
      digitalWrite(M2_pin, LOW);
      digitalWrite(M3_pin, LOW);
      digitalWrite(M4_pin, HIGH);
      break;
    default:
      digitalWrite(M1_pin, HIGH);
      digitalWrite(M2_pin, HIGH);
      digitalWrite(M3_pin, HIGH);
      digitalWrite(M4_pin, HIGH);
      break;
  }

}

void Receive_Mode_Set(RECV_MODE Recv_Mode)
{
  if (Recv_Mode == UART_MODE)
  {
    dacWrite(AGC_DA_pin, UART_GAIN);
    SWITCH_Enable(5);
    digitalWrite(CMP_EN, LOW);//打开比较器，接收新数据
  }
  else if (Recv_Mode == ADC_MODE)
  {
    dacWrite(AGC_DA_pin, ADC_GAIN);
    digitalWrite(CMP_EN, HIGH);//关闭比较器，准备ADC采样
  }
}

long Find_Sum(int *Samples)
{ long Sum_ = 0;
  for (int n = 0; n <= Ave_length - Filter_length; n++)
  {
    Sum_ = Sum_  + Samples[n];
  }
  return Sum_;
}


int Find_middle(int *AD_Value_Vec)
{
  if (Filter_length < 3)
    return AD_Value_Vec[0];
  else
  {
    int AD_samples[Filter_length];
    int k, n, m;
    int temp_AD;
    for (n = 0; n < Filter_length; n++)
    {
      AD_samples[n] = AD_Value_Vec[n];
    }

    for (m = 0; m <= Filter_length / 2; m++)
    {
      for (k = 0; k < Filter_length - 1 - m; k++)
      {
        if (AD_samples[k] > AD_samples[k + 1])
        {
          temp_AD = AD_samples[k];
          AD_samples[k] = AD_samples[k + 1];
          AD_samples[k + 1] = temp_AD;
        }
      }
    }
    return AD_samples[Filter_length / 2];
  }
}

void Mid_Abs_Filter(int *AD_Value_Vec)
{
  int n, temp;
  long Average_Value = 0;

  for (int n = 0; n <= Ave_length - 1; n++)
  {
    Average_Value = Average_Value + AD_Value_Vec[n];
  }
  Average_Value = Average_Value / Ave_length;

  for (n = 0; n <= Ave_length - 1; n++)
  {
    temp = AD_Value_Vec[n] - Average_Value;
    AD_Value_Vec[n] = abs(temp);
  }
  for (n = 0; n <= Ave_length - Filter_length; n++)
  {
    AD_Value_Vec[n] = Find_middle(&AD_Value_Vec[n]);
  }
}


void Update_AD_Value_abs_sum()
{
  int AD_Value[Ave_length];
  unsigned int received_data[Ave_length];

  SWITCH_Enable(1);
  delay(2);
  for (int n = 0; n <= Ave_length - 1; n++)
  {
    GPIO.out_w1tc = 1 << 5;
    received_data[n] = SPI.transfer16(0x0000);
    GPIO.out_w1ts = 1 << 5;
  }
  for (int n = 0; n <= Ave_length - 1; n++)
  {
    AD_Value[n] = int(received_data[n] << 18) >> 18;
  }
  SWITCH_Enable(2);
  delay(1);
  Mid_Abs_Filter(AD_Value);
  AD_Value_abs_sum_1 = Find_Sum(AD_Value) / Ave_length;

  for (int n = 0; n <= Ave_length - 1; n++)
  {
    GPIO.out_w1tc = 1 << 5;
    received_data[n] = SPI.transfer16(0x0000);
    GPIO.out_w1ts = 1 << 5;
  }
  for (int n = 0; n <= Ave_length - 1; n++)
  {
    AD_Value[n] = int(received_data[n] << 18) >> 18;
  }
  SWITCH_Enable(3);
  delay(1);
  Mid_Abs_Filter(AD_Value);
  AD_Value_abs_sum_2 = Find_Sum(AD_Value) / Ave_length;

  for (int n = 0; n <= Ave_length - 1; n++)
  {
    GPIO.out_w1tc = 1 << 5;
    received_data[n] = SPI.transfer16(0x0000);
    GPIO.out_w1ts = 1 << 5;
  }
  for (int n = 0; n <= Ave_length - 1; n++)
  {
    AD_Value[n] = int(received_data[n] << 18) >> 18;
  }
  SWITCH_Enable(4);
  delay(1);
  Mid_Abs_Filter(AD_Value);
  AD_Value_abs_sum_3 = Find_Sum(AD_Value) / Ave_length;

  for (int n = 0; n <= Ave_length - 1; n++)
  {
    GPIO.out_w1tc = 1 << 5;
    received_data[n] = SPI.transfer16(0x0000);
    GPIO.out_w1ts = 1 << 5;
  }
  for (int n = 0; n <= Ave_length - 1; n++)
  {
    AD_Value[n] = int(received_data[n] << 18) >> 18;
  }
  SWITCH_Enable(0);
  Mid_Abs_Filter(AD_Value);
  AD_Value_abs_sum_4 = Find_Sum(AD_Value) / Ave_length;

  ADC_GAIN = AGC_Gain_Select();
}


void Update_Inc_Vec_mea(float Inc_Vec_mea[3])
{
  Inc_Vec_mea[0] = float(Psuedo_V_PD[0][0] * AD_Value_abs_sum_1 + Psuedo_V_PD[0][1] * AD_Value_abs_sum_2 + Psuedo_V_PD[0][2] * AD_Value_abs_sum_3 + Psuedo_V_PD[0][3] * AD_Value_abs_sum_4) / 8192;
  Inc_Vec_mea[1] = float(Psuedo_V_PD[1][0] * AD_Value_abs_sum_1 + Psuedo_V_PD[1][1] * AD_Value_abs_sum_2 + Psuedo_V_PD[1][2] * AD_Value_abs_sum_3 + Psuedo_V_PD[1][3] * AD_Value_abs_sum_4) / 8192;
  Inc_Vec_mea[2] = float(Psuedo_V_PD[2][0] * AD_Value_abs_sum_1 + Psuedo_V_PD[2][1] * AD_Value_abs_sum_2 + Psuedo_V_PD[2][2] * AD_Value_abs_sum_3 + Psuedo_V_PD[2][3] * AD_Value_abs_sum_4) / 8192;
}

int Framehead_Detect()
{
  int LED_ID = -1;
  if (Serial.available() >= 3)
  {
    char start_char = Serial.read();
    if (start_char == START_CHAR)
    {
      char ID_str[ID_STR_LENGTH + 1];
      for (int n = 0; n < ID_STR_LENGTH; n++)
      {
        ID_str[n] = Serial.read();
        if (ID_str[n] == START_CHAR)
        {
          n = -1;
          if (Serial.available() < 2) {
            delayMicroseconds(100);
          }
        }
      }
      ID_str[ID_STR_LENGTH] = '\0';

      if (!strcmp(ID_str, ID_STR_0))
      {
        LED_ID = 0;
      }
      else if (!strcmp(ID_str, ID_STR_1))
      {
        LED_ID = 1;
      }
      // command
      else if (!strcmp(ID_str, CM_L))
      {
        LED_ID = 11;
      }
      else if (!strcmp(ID_str, CM_R))
      {
        LED_ID = 12;
      }
      else if (!strcmp(ID_str, CM_F))
      {
        LED_ID = 13;
      }
      else if (!strcmp(ID_str, CM_B))
      {
        LED_ID = 14;
      }
      else if (!strcmp(ID_str, CM_S))
      {
        LED_ID = 10;
      }
      else if (!strcmp(ID_str, CM_O))
      {
        LED_ID = 15;
      }
      else
      {
        //Serial.println(ID_str);
      }

    }
  }


  return LED_ID;
}
