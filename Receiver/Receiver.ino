#include <SPI.h>
#include <mcp_can.h>
#include <Servo.h>

// CAN 모듈 CS 핀
const int SPI_CS_PIN = 10;
  
// LED 출력 핀 (PWM 지원)
const int LED_PIN1 = 3;  // 바깥쪽
const int LED_PIN2 = 5;  // 안쪽

// Servo 제어 핀
const int SERVO_PIN = 2;

// 송신부와 동일한 CAN ID
const unsigned long CAN_ID_SPEED = 0x01;  // 속도 전송용
const unsigned long CAN_ID_LIDAR = 0x02;  // LiDAR 거리 전송용

MCP_CAN CAN(SPI_CS_PIN);
Servo servo;

// ──── 수신 버퍼 ────
unsigned char len = 0;
unsigned char buf[8];
unsigned long rxId = 0;

// ◾ 전역 변수: 가장 최근에 수신된 거리/속도값
int latestLidarDist = -1;   // 단위: mm
int latestSpeed = -1;       // 단위: km/h

void setup() {
  Serial.begin(115200);
  pinMode(LED_PIN1, OUTPUT);
  pinMode(LED_PIN2, OUTPUT);
  servo.attach(SERVO_PIN);

  while (CAN_OK != CAN.begin(MCP_ANY, CAN_500KBPS, MCP_8MHZ)) {
    Serial.println("CAN 초기화 실패, 재시도 중...");
    delay(100);
  }
  CAN.setMode(MCP_NORMAL);
  Serial.println("CAN 초기화 성공, 수신 대기 중...");
}

void loop() {
  if (CAN_MSGAVAIL == CAN.checkReceive()) {
    CAN.readMsgBuf(&rxId, &len, buf);

    Serial.print("수신 CAN ID=0x");
    if (rxId < 0x10) Serial.print('0');
    Serial.print(rxId, HEX);
    Serial.print("  | len=");
    Serial.println(len);

    Serial.print("데이터 (HEX): ");
    for (int i = 0; i < len; i++) {
      if (buf[i] < 0x10) Serial.print('0');
      Serial.print(buf[i], HEX);
      Serial.print(' ');
    }
    Serial.println();

    // 1) 속도 수신 처리
    if (rxId == CAN_ID_SPEED && len == 2) {
      latestSpeed = ((int)buf[0] << 8) | buf[1];
      Serial.print("→ 수신된 속도 (ID=0x01): ");
      Serial.print(latestSpeed);
      Serial.println(" km/h");

      applyActuation(latestSpeed, latestLidarDist);  // 거리 조건도 반영
    }

    // 2) LiDAR 거리 수신 처리
    else if (rxId == CAN_ID_LIDAR && len == 2) {
      latestLidarDist = ((int)buf[0] << 8) | buf[1];
      Serial.print("→ 수신된 LiDAR 거리 (ID=0x02): ");
      Serial.print(latestLidarDist);
      Serial.println(" mm");

      // 속도가 0이 아닐 경우에만 거리기반 반영
      if (latestSpeed > 0) {
        applyActuation(latestSpeed, latestLidarDist);
      }

      Serial.println("------------------------");
    }

    else {
      Serial.println("무시된 CAN 메시지 (ID 또는 길이 불일치)");
      Serial.println("------------------------");
    }
  }

  delay(50);
}

// LED 및 Servo 제어 함수
void applyActuation(int speed, int lidar) {
  int b1 = 0, b2 = 0, pct = 0;

  if (speed == 0) {
    b1 = b2 = 0;
    pct = 0;
    servo.write(140);
  }
  else if (lidar >= 0 && lidar <= 500) {
    b1 = 77;     // 바깥쪽 LED
    b2 = 0;      // 안쪽 LED 꺼짐
    pct = 30;
    servo.write(120);
  }
  else if (speed <= 30) {
    b1 = b2 = 77;
    pct = 30;
    servo.write(120);
  }
  else if (speed <= 70) {
    b1 = b2 = 179;
    pct = 70;
    servo.write(100);
  }
  else {
    b1 = b2 = 255;
    pct = 100;
    servo.write(80);
  }

  analogWrite(LED_PIN1, b1);
  analogWrite(LED_PIN2, b2);

  Serial.print("LED 밝기: ");
  Serial.print(pct);
  Serial.println("%");
  Serial.println("------------------------");
}
