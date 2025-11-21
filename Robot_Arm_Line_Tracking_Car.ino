/*
 * Robot Arm Line Tracking Car
 * 통합 기능:
 * - QD007 로봇팔 제어 (5개 서보: Chassis, Shoulder, Elbow, Wrist, Claws)
 * - QD001 라인트레이싱 (3개 센서)
 * - WiFi 및 앱 제어
 * - 장애물 회피 기능
 * - 따라가기 기능
 */

#include <WiFi.h>
#include "esp_camera.h"
#include <vehicle.h>
#include <ultrasonic.h>
#include <ESP32Servo.h>
#include <Arduino.h>
#include <ACB_CAR_ARM.h>

ACB_CAR_ARM CAR_ARM;

// 로봇팔 제어 변수
int Chassis_input, Shoulder_input, Elbow_input, Wrist_input, Claws_input;
int Chassis_silde, Shoulder_silde, Elbow_silde, Wrist_silde, Claws_silde;
int PTPX, PTPY, PTPZ;
bool record = false;

// 라인트레이싱 센서 핀 정의
#define Left_sensor           35
#define Middle_sensor         36
#define Right_sensor          39

// 명령 정의
#define CMD_RUN 1
#define CMD_GET 2
#define CMD_STANDBY 3
#define CMD_TRACK_1 4
#define CMD_TRACK_2 5
#define CMD_AVOID 6
#define CMD_FOLLOW 7

// WiFi 설정
const char *ssid = "Robot_Arm_Car"; // WiFi 이름
const char *password = "12345678"; // WiFi 비밀번호
WiFiServer server(100); // 서버 포트
WiFiClient client; // 클라이언트

vehicle Acebott; // 자동차
ultrasonic Ultrasonic; // 초음파 센서

// 라인트레이싱 변수
int Left_Tra_Value;
int Middle_Tra_Value;
int Right_Tra_Value;
int Black_Line = 2000; // 검은선 임계값
int Off_Road = 4000; // 도로 이탈 임계값
int speeds = 250; // 기본 속도
int leftDistance = 0;
int middleDistance = 0;
int rightDistance = 0;

// 통신 변수
String sendBuff;
String Version = "Firmware Version is 0.12.21";
byte dataLen, index_a = 0;
char buffer[52];
unsigned char prevc = 0;
bool isStart = false;
bool ED_client = true;
bool WA_en = false;
byte RX_package[17] = {0};
byte action = Stop, device;
byte val = 0;
char model_var = 0;
int UT_distance = 0;

unsigned long lastDataTimes = 0;
bool st = false;

// 버퍼 읽기/쓰기 함수
unsigned char readBuffer(int index_r)
{
  return buffer[index_r];
}

void writeBuffer(int index_w, unsigned char c)
{
  buffer[index_w] = c;
}

// 기능 모드 열거형
enum FUNCTION_MODE
{
  STANDBY,
  FOLLOW,
  TRACK_1,  // 2개 센서 라인트레이싱
  TRACK_2,  // 3개 센서 라인트레이싱 (QD001 스타일)
  AVOID,
} function_mode;

void setup()
{
  Serial.setTimeout(10);  // 시리얼 포트 타임아웃 10ms
  Serial.begin(115200);  // 시리얼 통신 초기화, 보드레이트 115200

  // Acebott 초기화
  Acebott.Init();
  
  // 초음파 센서 초기화 (Trig: 13, Echo: 14)
  Ultrasonic.Init(13, 14);
  
  // 로봇팔 초기화 (Chassis, Shoulder, Elbow, Wrist, Claws 핀)
  CAR_ARM.Chassis_angle_adjust(10);  // 기본 각도 조정
  CAR_ARM.Slight_adjust(0, 0);       // 미세 조정
  CAR_ARM.ARM_init(25, 26, 27, 33, 4);  // 서보 핀 초기화

  // 라인트레이싱 센서 핀 설정
  pinMode(Left_sensor, INPUT);   // 왼쪽 센서
  pinMode(Middle_sensor, INPUT); // 중앙 센서
  pinMode(Right_sensor, INPUT);  // 오른쪽 센서

  // 초기 정지
  Acebott.Move(Stop, 0);
  delay(3000);  // 3초 대기

  // WiFi AP 모드 설정
  WiFi.setTxPower(WIFI_POWER_19_5dBm);  // WiFi 전송 전력 설정
  WiFi.mode(WIFI_AP);  // AP 모드 설정
  WiFi.softAP(ssid, password, 5);  // WiFi 액세스 포인트 생성
  Serial.print("\r\n");
  Serial.print("Camera Ready! Use 'http://");  // 프롬프트 정보
  Serial.print(WiFi.softAPIP());  // AP IP 주소 출력
  Serial.println("' to connect");  // 프롬프트 정보

  delay(100);
  server.begin();  // 서버 시작
  delay(1000);

  // 앱 서버 시작
  CAR_ARM.startAppServer();
}

void loop()
{
  RXpack_func();  // 데이터 수신 및 처리
  // functionMode(); 호출은 RXpack_func() 내부에서 처리됨
}

// 기능 모드 처리
void functionMode()
{
  switch (function_mode)
  {
    case FOLLOW:
    {
      model3_func();  // 따라가기 모드
    }
    break;
    case TRACK_1:
    {
      model1_func();  // 2개 센서 라인트레이싱 모드
    }
    break;
    case TRACK_2:
    {
      model4_func();  // 3개 센서 라인트레이싱 모드 (QD001 스타일)
    }
    break;
    case AVOID:
    {
      model2_func();  // 장애물 회피 모드
    }
    break;
    default:
      break;
  }
}

// 모드 1: 2개 센서 라인트레이싱 (좌우 센서만 사용)
void model1_func()
{
  Left_Tra_Value = analogRead(Left_sensor);
  Right_Tra_Value = analogRead(Right_sensor);
  delay(5);
  
  // 양쪽 센서 모두 검은선 위
  if (Left_Tra_Value < Black_Line && Right_Tra_Value < Black_Line)
  {
    Acebott.Move(Forward, 130);
  }
  // 왼쪽 센서가 검은선 위, 오른쪽은 흰색 배경
  else if (Left_Tra_Value >= Black_Line && Right_Tra_Value < Black_Line)
  {
    Acebott.Move(Contrarotate, 150);  // 왼쪽으로 회전
  }
  // 오른쪽 센서가 검은선 위, 왼쪽은 흰색 배경
  else if (Left_Tra_Value < Black_Line && Right_Tra_Value >= Black_Line)
  {
    Acebott.Move(Clockwise, 150);  // 오른쪽으로 회전
  }
  // 양쪽 센서 모두 흰색 배경 (도로 이탈)
  else if (Left_Tra_Value >= Black_Line && Left_Tra_Value < Off_Road && 
           Right_Tra_Value >= Black_Line && Right_Tra_Value < Off_Road)
  {
    Acebott.Move(Stop, 0);
  }
  // 완전히 도로 이탈
  else if (Left_Tra_Value >= Off_Road && Right_Tra_Value >= Off_Road)
  {
    Acebott.Move(Stop, 0);
  }
}

// 모드 2: 장애물 회피
void model2_func()
{
  UT_distance = Ultrasonic.Ranging();
  middleDistance = UT_distance;

  if (middleDistance <= 25)
  {
    Acebott.Move(Stop, 0);
    delay(100);
    int randNumber = random(1, 4);
    switch (randNumber)
    {
      case 1:
        Acebott.Move(Backward, 180);
        delay(500);
        Acebott.Move(Move_Left, 180);
        delay(500);
        break;
      case 2:
        Acebott.Move(Clockwise, 180);
        delay(1000);
        break;
      case 3:
        Acebott.Move(Contrarotate, 180);
        delay(1000);
        break;
      case 4:
        Acebott.Move(Backward, 180);
        delay(500);
        Acebott.Move(Move_Right, 180);
        delay(500);
        break;
    }
  }
  else
  {
    Acebott.Move(Forward, 180);
  }
}

// 모드 3: 따라가기
void model3_func()
{
  UT_distance = Ultrasonic.Ranging();
  
  if (UT_distance < 15)
  {
    Acebott.Move(Backward, 200);
  }
  else if (15 <= UT_distance && UT_distance <= 20)
  {
    Acebott.Move(Stop, 0);
  }
  else if (20 <= UT_distance && UT_distance <= 25)
  {
    Acebott.Move(Forward, speeds - 70);
  }
  else if (25 <= UT_distance && UT_distance <= 50)
  {
    Acebott.Move(Forward, 220);
  }
  else
  {
    Acebott.Move(Stop, 0);
  }
}

// 모드 4: 3개 센서 라인트레이싱 (QD001 스타일 - 더 정교한 제어)
void model4_func()
{
  Left_Tra_Value = analogRead(Left_sensor);
  Middle_Tra_Value = analogRead(Middle_sensor);
  Right_Tra_Value = analogRead(Right_sensor);
  delay(5);
  
  // 중앙 센서만 검은선 위 (직진)
  if (Left_Tra_Value < Black_Line && Middle_Tra_Value >= Black_Line && Right_Tra_Value < Black_Line)
  {
    Acebott.Move(Forward, 180);
  }
  // 왼쪽과 중앙 센서가 검은선 위 (약간 우회전 필요)
  if (Left_Tra_Value < Black_Line && Middle_Tra_Value >= Black_Line && Right_Tra_Value >= Black_Line)
  {
    Acebott.Move(Forward, 180);
  }
  // 중앙과 오른쪽 센서가 검은선 위 (약간 좌회전 필요)
  if (Left_Tra_Value >= Black_Line && Middle_Tra_Value >= Black_Line && Right_Tra_Value < Black_Line)
  {
    Acebott.Move(Forward, 180);
  }
  // 왼쪽만 검은선 위 (왼쪽으로 회전)
  else if (Left_Tra_Value >= Black_Line && Middle_Tra_Value < Black_Line && Right_Tra_Value < Black_Line)
  {
    Acebott.Move(Contrarotate, 220);
  }
  // 오른쪽만 검은선 위 (오른쪽으로 회전)
  else if (Left_Tra_Value < Black_Line && Middle_Tra_Value < Black_Line && Right_Tra_Value >= Black_Line)
  {
    Acebott.Move(Clockwise, 220);
  }
  // 모든 센서가 도로 밖 (정지)
  else if (Left_Tra_Value >= Off_Road && Middle_Tra_Value >= Off_Road && Right_Tra_Value >= Off_Road)
  {
    Acebott.Move(Stop, 0);
  }
}

// 자동차 모듈 제어
void runModule(int device)
{
  val = readBuffer(12);
  switch (device)
  {
    case 0x0C:
    {
      switch (val)
      {
        case 0x01:
          Acebott.Move(Forward, speeds);
          break;
        case 0x02:
          Acebott.Move(Backward, speeds);
          break;
        case 0x03:
          Acebott.Move(Move_Left, speeds);
          break;
        case 0x04:
          Acebott.Move(Move_Right, speeds);
          break;
        case 0x05:
          Acebott.Move(Top_Left, speeds);
          break;
        case 0x06:
          Acebott.Move(Bottom_Left, speeds);
          break;
        case 0x07:
          Acebott.Move(Top_Right, speeds);
          break;
        case 0x08:
          Acebott.Move(Bottom_Right, speeds);
          break;
        case 0x0A:
          Acebott.Move(Clockwise, speeds);
          break;
        case 0x09:
          Acebott.Move(Contrarotate, speeds);
          break;
        case 0x00:
          Acebott.Move(Stop, 0);
          break;
        default:
          break;
      }
    }
    break;
    case 0x0D:
    {
      speeds = val;
    }
    break;
  }
}

// 데이터 파싱
void parseData()
{
  isStart = false;
  int action = readBuffer(9);
  int device = readBuffer(10);
  switch (action)
  {
    case CMD_RUN:
      function_mode = STANDBY;
      runModule(device);
      break;
    case CMD_STANDBY:
      function_mode = STANDBY;
      Acebott.Move(Stop, 0);
      break;
    case CMD_TRACK_1:
      function_mode = TRACK_1;  // 2개 센서 라인트레이싱
      break;
    case CMD_TRACK_2:
      function_mode = TRACK_2;  // 3개 센서 라인트레이싱
      break;
    case CMD_AVOID:
      function_mode = AVOID;  // 장애물 회피
      break;
    case CMD_FOLLOW:
      function_mode = FOLLOW;  // 따라가기
      break;
    default:
      break;
  }
}

// 데이터 수신 및 처리 (메인 함수)
void RXpack_func()
{
  client = server.available();  // 클라이언트 연결 대기
  if (client)  // 클라이언트가 연결된 경우
  {
    WA_en = true;  // 쓰기 활성화
    ED_client = true;  // 클라이언트 연결 플래그 설정
    Serial.println("[Client connected]");  // 클라이언트 연결 정보 출력
    
    unsigned long previousMillis = millis();
    const unsigned long timeoutDuration = 2000;
    
    while (client.connected())  // 클라이언트가 연결되어 있는 동안
    {
      // 로봇팔 제어 처리
      if (CAR_ARM.val == 3)
      {
        // 대기 상태
      }
      // 로봇팔 직접 입력 제어
      else if (CAR_ARM.val == 21)
      {
        Chassis_input = CAR_ARM.Chassis_Silde_Angle;
        CAR_ARM.ChassisCmd(Chassis_input);
        CAR_ARM.chassis_angle = Chassis_input;
        CAR_ARM.val = 3;
      }
      else if (CAR_ARM.val == 22)
      {
        Shoulder_input = CAR_ARM.Shoulder_Silde_Angle;
        CAR_ARM.ShoulderCmd(Shoulder_input);
        CAR_ARM.shoulder_angle = Shoulder_input;
        CAR_ARM.val = 3;
      }
      else if (CAR_ARM.val == 23)
      {
        Elbow_input = CAR_ARM.Elbow_Silde_Angle;
        CAR_ARM.ElbowCmd(Elbow_input);
        CAR_ARM.elbow_angle = Elbow_input;
        CAR_ARM.val = 3;
      }
      else if (CAR_ARM.val == 24)
      {
        Claws_input = CAR_ARM.Claws_Silde_Angle;
        CAR_ARM.ClawsCmd(Claws_input);
        CAR_ARM.claws_angle = Claws_input;
        CAR_ARM.val = 3;
      }
      else if (CAR_ARM.val == 29)
      {
        Wrist_input = CAR_ARM.Wrist_Silde_Angle;
        CAR_ARM.WristCmd(Wrist_input);
        CAR_ARM.wrist_angle = Wrist_input;
        CAR_ARM.val = 3;
      }
      // 로봇팔 슬라이더 제어
      else if (CAR_ARM.val == 25)
      {
        Chassis_silde = CAR_ARM.Chassis_Silde_Angle;
        CAR_ARM.Silde_ChassisCmd(Chassis_silde);
        CAR_ARM.chassis_angle = Chassis_silde;
        CAR_ARM.val = 3;
      }
      else if (CAR_ARM.val == 26)
      {
        Shoulder_silde = CAR_ARM.Shoulder_Silde_Angle;
        CAR_ARM.Silde_ShoulderCmd(Shoulder_silde);
        CAR_ARM.shoulder_angle = Shoulder_silde;
        CAR_ARM.val = 3;
      }
      else if (CAR_ARM.val == 27)
      {
        Elbow_silde = CAR_ARM.Elbow_Silde_Angle;
        CAR_ARM.Silde_ElbowCmd(Elbow_silde);
        CAR_ARM.elbow_angle = Elbow_silde;
        CAR_ARM.val = 3;
      }
      else if (CAR_ARM.val == 28)
      {
        Claws_silde = CAR_ARM.Claws_Silde_Angle;
        CAR_ARM.Silde_ClawsCmd(Claws_silde);
        CAR_ARM.claws_angle = Claws_silde;
        CAR_ARM.val = 3;
      }
      else if (CAR_ARM.val == 30)
      {
        Wrist_silde = CAR_ARM.Wrist_Silde_Angle;
        CAR_ARM.Silde_WristCmd(Wrist_silde);
        CAR_ARM.wrist_angle = Wrist_silde;
        CAR_ARM.val = 3;
      }
      // 모드 제어
      else if (CAR_ARM.val == 31 && record)  // 저장
      {
        CAR_ARM.saveState();
        delay(200);
        CAR_ARM.val = 3;
      }
      else if (CAR_ARM.val == 32)  // 녹화 종료
      {
        record = true;
      }
      else if (CAR_ARM.val == 33)  // 녹화 시작
      {
        record = false;
      }
      else if (CAR_ARM.val == 34 && !record)  // 실행
      {
        CAR_ARM.executeStates();
        delay(200);
        CAR_ARM.val = 3;
      }
      else if (CAR_ARM.val == 35 && !record)  // 리셋
      {
        CAR_ARM.clearSavedStates();
        delay(200);
        CAR_ARM.val = 3;
      }
      // 모드 선택
      else if (CAR_ARM.val == 40)  // 0
      {
        CAR_ARM.mode = 0;
      }
      else if (CAR_ARM.val == 41)  // 1
      {
        CAR_ARM.mode = 1;
      }
      else if (CAR_ARM.val == 42)  // 2
      {
        CAR_ARM.mode = 2;
      }
      else if (CAR_ARM.val == 43)  // 3
      {
        CAR_ARM.mode = 3;
      }
      else if (CAR_ARM.val == 44)  // 4
      {
        CAR_ARM.mode = 4;
      }
      else if (CAR_ARM.val == 45)  // 5
      {
        CAR_ARM.mode = 5;
      }
      else if (CAR_ARM.val == 46)  // 6
      {
        CAR_ARM.mode = 6;
      }
      // PTP 제어
      else if (CAR_ARM.val == 54)  // PTP
      {
        CAR_ARM.PtpCmd(CAR_ARM.PTP_X, CAR_ARM.PTP_Y, CAR_ARM.PTP_Z);
        delay(100);
        CAR_ARM.val = 3;
      }
      // 원점 복귀
      else if (CAR_ARM.val == 70)  // Zero
      {
        CAR_ARM.Zero();
        CAR_ARM.val = 3;
      }

      // 타임아웃 체크
      if ((millis() - previousMillis) > timeoutDuration && client.available() == 0 && st == true)
      {
        break;
      }

      // 클라이언트 데이터 수신
      if (client.available())
      {
        previousMillis = millis();
        unsigned char c = client.read() & 0xff;  // 데이터 읽기
        Serial.write(c);  // 받은 데이터 출력
        st = false;
        
        if (c == 200)
        {
          st = true;
        }
        
        // 데이터 패킷 시작 감지
        if (c == 0x55 && isStart == false)
        {
          if (prevc == 0xff)
          {
            index_a = 1;
            isStart = true;
          }
        }
        else
        {
          prevc = c;
          if (isStart)
          {
            if (index_a == 2)
            {
              dataLen = c;
            }
            else if (index_a > 2)
            {
              dataLen--;
            }
            writeBuffer(index_a, c);
          }
        }
        index_a++;
        
        if (index_a > 120)
        {
          index_a = 0;
          isStart = false;
        }
        
        // 데이터 패킷 수신 완료
        if (isStart && dataLen == 0 && index_a > 3)
        {
          isStart = false;
          parseData();  // 데이터 파싱
          index_a = 0;
        }
      }
      
      // 기능 모드 실행
      functionMode();
      
      // 시리얼 데이터 전송
      if (Serial.available())
      {
        char c = Serial.read();
        sendBuff += c;
        client.print(sendBuff);
        Serial.print(sendBuff);
        sendBuff = "";
      }
    }
    
    // 클라이언트 연결 종료
    client.stop();
    Acebott.Move(Stop, 0);
    Serial.println("[Client disconnected]");
  }
  else  // 클라이언트가 연결되지 않은 경우
  {
    if (ED_client == true)
    {
      ED_client = false;
    }
  }
}

