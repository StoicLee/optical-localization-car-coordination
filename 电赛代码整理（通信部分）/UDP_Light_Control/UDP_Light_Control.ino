#include <WiFi.h>
#include <WiFiUdp.h>
#include <SPI.h>
#include "esp_wifi.h"

#define STR_LENGTH 256
#define DC_THRESHOLD 20
#define AC_THRESHOLD 10
#define TEMP_THRESHOLD 260

#define DC_SS 26
#define AC_SS 27

#define VSPI_MISO   MISO
#define VSPI_MOSI   MOSI
#define VSPI_SCLK   SCK
#define VSPI_SS     SS


const int DAC_pin = 25;

const int Ch1_En_Pin = 17;
const int Ch2_En_Pin = 4;
const int Ch3_En_Pin = 2;
const int Ch4_En_Pin = 15;

const int Temp_Pin = 39;

static const int spiClk = 1000000; // 1 MHz

SPIClass * vspi = NULL;
SPIClass * hspi = NULL;

// WiFi network name and password:
const char * networkName = "LED_Router_1";
const char * networkPswd = "13512509745";

// IP address to send UDP data to:
// either use the ip address of the server or
// a network broadcast address
const char * udpAddress = "192.168.0.100";//目标IP地址
const int udpPort = 3333;//目标端口
char incomingPacket[STR_LENGTH];//接收数据

//Are we currently connected?
boolean connected = false;

//The udp library class
WiFiUDP udp;

unsigned long Timer_Benchmark;

// command strings: S11*5 LEFT TURN, S22 RIGHT TURN, S44 STOP, S66 MOVE FORWARD, S77 MOVE BACKWARD
const char* left_command      ="S11S11S11S11S11";
const char* right_command     ="S22S22S22S22S22";
const char* stop_command      ="S44S44S44S44S44";
const char* forward_command   ="S66S66S66S66S66";
const char* backward_command  ="S77S77S77S77S77";
const char* out_command       ="S00S00S00S00S00";
int is_move[2] = {0,0}; // [0] means move pattern, [1] means move or not

// NOTE: S33*5 IS FOR LED1, S55*5 IS FOR LED2
struct LED_Parameters {
  uint8_t AC_Level;//J
  uint8_t DC_Level;//Z
  boolean Channel_Flag[4];//G
};

struct Frame_Parameters {
  char Frame_Head[STR_LENGTH];//H
  char ID_index[STR_LENGTH];//I
  uint32_t Recwave_Length;//L
  char Frame_End[STR_LENGTH];//E
  uint16_t Transmit_Period;//P
  uint32_t Baud_Rate;//R
  boolean Random_Access;//A
  boolean Recwave_Only;//W
  boolean Signal_Off;//f
  uint16_t Random_Delay_Range_Min;//d
  uint16_t Random_Delay_Range_Max;//D
  uint16_t Timer_Offset;//t
};


LED_Parameters LED_Setting = {1, 1, {true, true, true, true}}; //AC,DC,Flags
Frame_Parameters Frame_Setting = {"Head", "ID", 16, "End", 10, 115200, false, true, false, 10, 100, 0};


void setup() {
  All_LED_OFF();
  Serial.begin(115200);

  vspi = new SPIClass(VSPI);
  vspi->begin();

  pinMode(AC_SS, OUTPUT);


  pinMode(Temp_Pin, INPUT);

  IPAddress staticIP(192, 168, 0, 106);
  IPAddress gateway(192, 168, 0, 1);
  IPAddress subnet(255, 255, 255, 0);
  IPAddress dns(192, 168, 0, 1);

  //esp_wifi_set_max_tx_power(8);
  connectToWiFi(networkName, networkPswd);

  while (WiFi.config(staticIP, gateway, subnet, dns, dns) == false);
  udp.begin(3333);

  Set_LED_Parameters();//置于wifi之后
  // Timer_Benchmark 为基准点，即计时起点
  Timer_Benchmark = millis();
}

void Set_LED_Parameters()
{
  if (LED_Setting.DC_Level > DC_THRESHOLD) {
    LED_Setting.DC_Level = DC_THRESHOLD;
  }
  if (LED_Setting.AC_Level > AC_THRESHOLD) {
    LED_Setting.AC_Level = AC_THRESHOLD;
  }
  dacWrite(DC_SS, LED_Setting.DC_Level);
  spiCommand(vspi, LED_Setting.AC_Level, AC_SS);
  if (LED_Setting.Channel_Flag[0])
  {
    pinMode(Ch1_En_Pin, INPUT);
  }
  else
  {
    pinMode(Ch1_En_Pin, OUTPUT);
    digitalWrite(Ch1_En_Pin, HIGH);
  }

  if (LED_Setting.Channel_Flag[1])
  {
    pinMode(Ch2_En_Pin, INPUT);
  }
  else
  {
    pinMode(Ch2_En_Pin, OUTPUT);
    digitalWrite(Ch2_En_Pin, HIGH);
  }

  if (LED_Setting.Channel_Flag[2])
  {
    pinMode(Ch3_En_Pin, INPUT);
  }
  else
  {
    pinMode(Ch3_En_Pin, OUTPUT);
    digitalWrite(Ch3_En_Pin, HIGH);
  }

  if (LED_Setting.Channel_Flag[3])
  {
    pinMode(Ch4_En_Pin, INPUT);
  }
  else
  {
    pinMode(Ch4_En_Pin, OUTPUT);
    digitalWrite(Ch4_En_Pin, HIGH);
  }

  Serial.println("LED Set...");
}

void Transmit_Frame()
{
  int n;
  Serial.write(Frame_Setting.Frame_Head);
  Serial.write(Frame_Setting.ID_index);
  for (int n = 0; n < Frame_Setting.Recwave_Length; n++)
  {
    Serial.write('U');
  }
  Serial.write(Frame_Setting.Frame_End);
  if (Frame_Setting.Random_Access == true)
  {
    delay(random(Frame_Setting.Random_Delay_Range_Min, Frame_Setting.Random_Delay_Range_Max));
  }

}


void loop() {
  static bool LED_ON = true;
  if (millis() % 1000 == 0)
  {
    int Current_temp_index = analogRead(Temp_Pin);
    if (Current_temp_index < TEMP_THRESHOLD)
    {
      LED_ON = false;
      All_LED_OFF();
      udp.printf("LEDs shut down due to high temperature! E\n");
    }
    else if (Current_temp_index > 3 * TEMP_THRESHOLD && LED_ON == false)
    {
      LED_ON = true;
      Set_LED_Parameters();
      udp.printf("LEDs are turned on.\n");
    }
  }
  if (Frame_Setting.Recwave_Only)
  {
    Serial.print("UUUUUUUUUUUUUUUUUUUUUUUUUUUUUUUUUUUUUUUUU");//只发送方波
  }
  else if (Frame_Setting.Signal_Off) {}
  else if (is_move[1] == 1){
    if ((millis() - Timer_Benchmark) % Frame_Setting.Transmit_Period == Frame_Setting.Timer_Offset)
    {
      // Transmit_Frame();
      if(is_move[0] == 1){
        Serial.write(left_command);
      }
      else if(is_move[0] == 2){
        Serial.write(right_command);
      }
      else if(is_move[0] == 3){
        Serial.write(forward_command);
      }
      else if(is_move[0] == 4){
        Serial.write(backward_command);
      }
      else if(is_move[0] == 0){
        Serial.write(stop_command);
      }
      else if(is_move[0] == 5){
        Serial.write(out_command);
      }
      // Serial.write(Frame_Setting.Frame_Head);
      for (int n = 0; n < Frame_Setting.Recwave_Length; n++)
      {
        Serial.write('U');
      }
      
      is_move[1] = 0;
    }
    
  }
  else
  {
    // used for avoid multiple output in series of loops, because 1ms takes multiple loops
    static bool Transmit_En = true;
    if ((millis() - Timer_Benchmark) % Frame_Setting.Transmit_Period == Frame_Setting.Timer_Offset)
    {
      if (Transmit_En == true)
      {
        Transmit_En = false;
        Transmit_Frame();
      }
    }
    else
    {
      Transmit_En = true;
    }
  }
  AT_Command();
}

void AT_Command()
{
  if (connected) {
    int Data_length = udp.parsePacket(); //获取接收的数据的长度
    if (Data_length) //如果有数据那么Data_length不为0，无数据Data_length为0
    {
      int len = udp.read(incomingPacket, STR_LENGTH);  //读取数据，将数据保存在数组incomingPacket中
      if (len > 0)  //为了避免获取的数据后面乱码做的判断
      {
        incomingPacket[len] = '\0';
      }
      //Serial.println(incomingPacket);

      if (incomingPacket[0] == 'A' && incomingPacket[1] == 'T')
      {
        udp.beginPacket(udpAddress, udpPort);
        switch (incomingPacket[2])
        {
          case 'H':
            {
              for (int n = 0; n < STR_LENGTH; n++)
              {
                Frame_Setting.Frame_Head[n] = incomingPacket[n + 3];
              }
              udp.printf("FrameHead Updated to \"");
              udp.printf(Frame_Setting.Frame_Head);
              udp.printf("\"\n");
              break;
            }
          case 'I':
            {
              for (int n = 0; n < STR_LENGTH; n++)
              {
                Frame_Setting.ID_index[n] = incomingPacket[n + 3];

              }
              // char temp[STR_LENGTh] = Frame_Setting.ID_index;
              // temp[STR_LENGTh - 1] = '\n';
              udp.printf("ID_index Updated to \"");
              udp.printf(Frame_Setting.ID_index);
              // udp.printf(temp);
              udp.printf("\"\n");
              break;
            }
          case 'L':
            {
              char *str_left;
              Frame_Setting.Recwave_Length = strtoul(&incomingPacket[3], &str_left, 10);
              udp.printf("Recwave_Length updated to %lu\n", Frame_Setting.Recwave_Length);
              break;
            }
          case 'E':
            {
              for (int n = 0; n < STR_LENGTH; n++)
              {
                Frame_Setting.Frame_End[n] = incomingPacket[n + 3];
              }
              udp.printf("FrameEnd Updated to \"");
              udp.printf(Frame_Setting.Frame_End);
              udp.printf("\"\n");
              break;
            }
          case 'P':
            {
              Frame_Setting.Transmit_Period = atoi(&incomingPacket[3]);
              udp.printf("Transmit_Period updated to %u\n", Frame_Setting.Transmit_Period);
              break;
            }
          case 'R':
            {
              char *str_left;
              Frame_Setting.Baud_Rate = strtoul(&incomingPacket[3], &str_left, 10);
              udp.printf("Baud_Rate updated to %lu\n", Frame_Setting.Baud_Rate);
              Serial.begin(Frame_Setting.Baud_Rate);
              break;
            }
          case 'A':
            {
              Frame_Setting.Random_Access = incomingPacket[3] - '0';
              udp.printf("Random_Access updated to %u\n", Frame_Setting.Random_Access);
              break;
            }
          case 'W':
            {
              Frame_Setting.Recwave_Only = incomingPacket[3] - '0';
              if (Frame_Setting.Recwave_Only)
              {
                udp.printf("Transmitting rectangular wave at %lu baud\n", Frame_Setting.Baud_Rate);
              }
              else
              {
                udp.printf("Transmitting rectangular wave off\n");
              }
              break;
            }
          case 'f':
            {
              Frame_Setting.Signal_Off = incomingPacket[3] - '0';
              if (Frame_Setting.Signal_Off)
              {
                udp.printf("Signals off\n");
              }
              else
              {
                udp.printf("Signals on\n");
              }
              break;
            }
          case 'd':
            {
              Frame_Setting.Random_Delay_Range_Min = atoi(&incomingPacket[3]);
              udp.printf("Random_Delay_Range_Min updated to %u \n", Frame_Setting.Random_Delay_Range_Min);
              break;
            }
          case 'D':
            {
              Frame_Setting.Random_Delay_Range_Max = atoi(&incomingPacket[3]);
              udp.printf("Random_Delay_Range_Max updated to %u \n", Frame_Setting.Random_Delay_Range_Max);
              break;
            }
          case 'J':
            {
              LED_Setting.AC_Level = atoi(&incomingPacket[3]);
              udp.printf("AC_Level updated to %u\n", LED_Setting.AC_Level);
              Set_LED_Parameters();
              break;
            }
          case 'Z':
            {
              LED_Setting.DC_Level = atoi(&incomingPacket[3]);
              float temp_AC_Level = (float(LED_Setting.DC_Level) / 58 - 0.12) / 0.038 - 1;
              if (temp_AC_Level > AC_THRESHOLD)
              {
                temp_AC_Level = AC_THRESHOLD;
              }
              else if (temp_AC_Level < 0)
              {
                temp_AC_Level = 0;
              }
              LED_Setting.AC_Level = uint8_t(int(temp_AC_Level));
              udp.printf("DC_Level updated to %u\n", LED_Setting.DC_Level);
              udp.printf("AC_Level updated to %u\n", LED_Setting.AC_Level);
              Set_LED_Parameters();
              break;
            }
          case 't'://定时器偏置
            {
              Frame_Setting.Timer_Offset = atoi(&incomingPacket[3]);
              // 等价于 Frame_Setting.Timer_Offset = atoi(incomingPacket + 3);
              udp.printf("Timer_Offset updated to %u\n", Frame_Setting.Timer_Offset);
              break;
            }
          case 'G'://模拟通道开关
            {
              if (incomingPacket[3] == '0')
              {
                LED_Setting.Channel_Flag[0] = false;
              }
              else if (incomingPacket[3] == '1')
              {
                LED_Setting.Channel_Flag[0] = true;
              }

              if (incomingPacket[4] == '0')
              {
                LED_Setting.Channel_Flag[1] = false;
              }
              else if (incomingPacket[4] == '1')
              {
                LED_Setting.Channel_Flag[1] = true;
              }

              if (incomingPacket[5] == '0')
              {
                LED_Setting.Channel_Flag[2] = false;
              }
              else if (incomingPacket[5] == '1')
              {
                LED_Setting.Channel_Flag[2] = true;
              }

              if (incomingPacket[6] == '0')
              {
                LED_Setting.Channel_Flag[3] = false;
              }
              else if (incomingPacket[6] == '1')
              {
                LED_Setting.Channel_Flag[3] = true;
              }
              Set_LED_Parameters();

              break;
            }
          case 'C':
            {
              udp.printf("\n\nType \"ATF\" to Flash the LED.\n");
              udp.printf("Type \"ATr\" to reset Timer_Benchmark.\n");
              udp.printf("Type \"ATf+1/0\" to stop/start LED signal; \n");
              udp.printf("Type \"ATW+0/1\" to stop/start rectangular wave; \n");
              udp.printf("Type \"ATc\" to show current signal parameters \n");
              udp.printf("When Recwave_Only=0 and Signal_Off=0, transmit [FrameHead,ID,Rectangular Wave,FrameEnd]\n\n");
              udp.printf("To set the signal parameters, type \"AT+code+\", where code =:\n");
              udp.printf("H+\"XXX\" to change frame head to \"XXX\"; \n");
              udp.printf("I+\"XXX\" to change frame ID to \"XXX\"; \n");
              udp.printf("L+NUM to change Rectangular wave length to NUM; \n");
              udp.printf("E+\"XXX\" to change frame end to \"XXX\"; \n");
              udp.printf("P+NUM to change frame period to NUM ms; \n");
              udp.printf("R+NUM to change baud rate to NUM baud; \n");
              udp.printf("A+0/1 to turn off/on random access; \n");
              udp.printf("D+NUM to change max random delay to NUM ms (valid only when random access is on); \n");
              udp.printf("d+NUM to change min random delay to NUM ms (valid only when random access is on); \n");
              udp.printf("t+NUM to change the timer offset to NUM ms; \n");
              udp.printf("J+NUM to change AC level to NUM (DO NOT > 50); \n");
              udp.printf("Z+NUM to change DC level to NUM (DO NOT > 50); \n");
              udp.printf("G+\"XXXX\" to turn on/off the LED driving channels (1111 = all on, 0000 = all off); \n");


              break;
            }
          case 'c':
            {
              udp.printf("\n\nTemperature Index is ");
              udp.printf(Temp_Measure()); udp.printf("\n");

              udp.printf("FrameHead is \"");
              udp.printf(Frame_Setting.Frame_Head);
              udp.printf("\"\n");

              udp.printf("ID_index is \"");
              udp.printf(Frame_Setting.ID_index);
              udp.printf("\"\n");

              udp.printf("Recwave_Length is %lu\n", Frame_Setting.Recwave_Length);

              udp.printf("FrameEnd is \"");
              udp.printf(Frame_Setting.Frame_End);
              udp.printf("\"\n");

              udp.printf("Transmit_Period is %u\n", Frame_Setting.Transmit_Period);

              udp.printf("Baud_Rate updated to %lu\n", Frame_Setting.Baud_Rate);

              udp.printf("Random_Access is %u\n", Frame_Setting.Random_Access);

              udp.printf("Recwave_Only is %u\n", Frame_Setting.Recwave_Only);

              udp.printf("Signal_Off is %u\n", Frame_Setting.Signal_Off);

              udp.printf("Random_Delay_Range is [%u,%u]\n", Frame_Setting.Random_Delay_Range_Min, Frame_Setting.Random_Delay_Range_Max);

              udp.printf("Timer_Offset is %u\n", Frame_Setting.Timer_Offset);
              udp.printf("DC_Level is %u\n", LED_Setting.DC_Level);
              udp.printf("AC_Level is %u\n", LED_Setting.AC_Level);
              udp.printf("LED Channel Flags are (%u,%u,%u,%u)\n", LED_Setting.Channel_Flag[0], LED_Setting.Channel_Flag[1], LED_Setting.Channel_Flag[2], LED_Setting.Channel_Flag[3]);
              Set_LED_Parameters();
              break;
            }
          case 'F':
            {
              Flash_LED();
              udp.printf("LED Flashed...\n");
              break;
            }
          case 'r':
            {
              Timer_Benchmark = millis();
              udp.printf("Timer_Benchmark has been reset...\n");
              break;
            }
          // move commands
          case '1':
            {
              is_move[1] = 1;
              is_move[0] = 1;
              udp.printf("moving left...\n");
              break;
            }
          case '2':
            {
              is_move[1] = 1;
              is_move[0] = 2;
              udp.printf("moving right...\n");
              break;
            }
          case '0':
            {
              is_move[1] = 1;
              is_move[0] = 0;
              udp.printf("stop moving...\n");
              break;
            }
          case '3':
            {
              is_move[1] = 1;
              is_move[0] = 3;
              udp.printf("moving forward...\n");
              break;
            }
          case '4':
            {
              is_move[1] = 1;
              is_move[0] = 4;
              udp.printf("moving backward...\n");
              break;
            }
          case '5':
            {
              is_move[1] = 1;
              is_move[0] = 5;
              udp.printf("get out of control...\n");
              break;
            }
          default:
            {
              udp.printf("Unable to recognize the AT code...\n");
              break;
            }
        }
        udp.endPacket();
      }
    }
  }
}

void connectToWiFi(const char * ssid, const char * pwd) {
  Serial.println("Connecting to WiFi network: " + String(ssid));

  // delete old config
  WiFi.disconnect(true);
  //register event handler
  WiFi.onEvent(WiFiEvent);

  //Initiate connection
  WiFi.begin(ssid, pwd);

  Serial.println("Waiting for WIFI connection...");
}

//wifi event handler
void WiFiEvent(WiFiEvent_t event) {
  switch (event) {
    case ARDUINO_EVENT_WIFI_STA_GOT_IP:
      //When connected set
      Serial.print("WiFi connected! IP address: ");
      Serial.println(WiFi.localIP());
      //initializes the UDP state
      //This initializes the transfer buffer
      udp.begin(WiFi.localIP(), udpPort);
      connected = true;
      break;
    case ARDUINO_EVENT_WIFI_STA_DISCONNECTED:
      Serial.println("WiFi lost connection");
      connected = false;
      break;
  }
}

void spiCommand(SPIClass *spi, byte data, int AC_DC_SS) {
  //use it as you would the regular arduino SPI API
  spi->beginTransaction(SPISettings(spiClk, MSBFIRST, SPI_MODE0));
  digitalWrite(AC_DC_SS, LOW); //pull SS slow to prep other end for transfer
  spi->transfer(data);
  digitalWrite(AC_DC_SS, HIGH); //pull ss high to signify end of data transfer
  spi->endTransaction();
}

void Flash_LED()
{
  dacWrite(DC_SS, 0);
  delay(500);
  dacWrite(DC_SS, LED_Setting.DC_Level);
  delay(500);
  dacWrite(DC_SS, 0);
  delay(500);
  dacWrite(DC_SS, LED_Setting.DC_Level);
  delay(500);
}

void All_LED_OFF()
{
  pinMode(Ch1_En_Pin, OUTPUT);
  digitalWrite(Ch1_En_Pin, HIGH);
  pinMode(Ch2_En_Pin, OUTPUT);
  digitalWrite(Ch2_En_Pin, HIGH);
  pinMode(Ch3_En_Pin, OUTPUT);
  digitalWrite(Ch3_En_Pin, HIGH);
  pinMode(Ch4_En_Pin, OUTPUT);
  digitalWrite(Ch4_En_Pin, HIGH);
}

char* Temp_Measure()
{ static char Temp_char[8];
  itoa(analogRead(Temp_Pin), Temp_char, 10);
  return Temp_char;
}
