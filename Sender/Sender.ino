// 송신용 아두이노
// 모터드라이버로부터 속도값, 거리값 전달 받아서 can메시지로 전송

#include <SPI.h>
#include <mcp_can.h>
#include <SoftwareSerial.h>

// SoftwareSerial: HC-06 → 송신 아두이노 (속도/거리 입력)
SoftwareSerial LINK(4, -1);  // RX=4, TX 없음

// CAN ID 정의
const unsigned long CAN_ID_SPEED = 0x01;  // 속도 전송용
const unsigned long CAN_ID_LIDAR = 0x02;  // LiDAR 거리 전송용

const int SPI_CS_PIN = 10;
MCP_CAN CAN(SPI_CS_PIN);

String lineBuffer = "";    // LiDAR 숫자를 모으는 버퍼
char   lastCmd    = '\0';
int    currentSpeed = 0;   // 0, 30, 60, 100 (km/h)

void setup() {
  Serial.begin(9600);
  LINK.begin(9600);

  // CAN 초기화(500kbps, 8MHz)
  while (CAN_OK != CAN.begin(MCP_ANY, CAN_500KBPS, MCP_8MHZ)) {
    Serial.println("CAN 초기화 실패, 재시도 중...");
    delay(100);
  }
  CAN.setMode(MCP_NORMAL);
  Serial.println("CAN 초기화 성공, 송신 준비 완료");
  Serial.println("=================================");
}

void loop() {
  // LINK(SoftwareSerial)로부터 한 글자씩 읽기
  while (LINK.available()) {
    char c  = LINK.read();
    char up = toupper(c);

    // ── 1) 속도 명령(Q/W/E/S) 처리 ──
    //    lineBuffer가 비어 있을 때만 인식
    if ((up == 'Q' || up == 'W' || up == 'E' || up == 'S') && lineBuffer.length() == 0) {
      if (up != lastCmd) {
        lastCmd = up;
        switch (up) {
          case 'Q':  currentSpeed = 30;  Serial.println("[앱] 속도 설정: 30 km/h");  break;
          case 'W':  currentSpeed = 60;  Serial.println("[앱] 속도 설정: 60 km/h");  break;
          case 'E':  currentSpeed = 100; Serial.println("[앱] 속도 설정: 100 km/h"); break;
          case 'S':  currentSpeed = 0;   Serial.println("[앱] 속도 설정: 0 km/h (정지)"); break;
        }

        // CAN 전송: currentSpeed → 2바이트
        byte bufSpd[2];
        bufSpd[0] = (currentSpeed >> 8) & 0xFF;  // 상위 8비트
        bufSpd[1] = currentSpeed & 0xFF;         // 하위 8비트
        if (CAN.sendMsgBuf(CAN_ID_SPEED, 0, 2, bufSpd) == CAN_OK) {
          Serial.print("[CAN TX] ID=0x01, Data=");
          for (int i = 0; i < 2; i++) {
            if (bufSpd[i] < 0x10) Serial.print('0');
            Serial.print(bufSpd[i], HEX);
            Serial.print(' ');
          }
          Serial.print(" | speed=");
          Serial.print(currentSpeed);
          Serial.println(" km/h");
        } else {
          Serial.println("[오류] 속도 CAN 전송 실패");
        }
      }
      continue;
    }

    // ── 2) 숫자(0~9)로 LiDAR 거리값 수집 ──
    if (c >= '0' && c <= '9') {
      lineBuffer += c;
      if (lineBuffer.length() > 8) {
        // 버퍼 오버플로우 방지
        lineBuffer = "";
      }
      continue;
    }

    // ── 3) 개행(\n 또는 \r)이 들어오면 LiDAR 전송 ──
    if ((c == '\n' || c == '\r') && lineBuffer.length() > 0) {
      int lidarDistance = lineBuffer.toInt();
      Serial.print("[LiDAR] 거리 수신: ");
      Serial.print(lidarDistance);
      Serial.println(" mm");

      // CAN 전송: LiDAR(distance) → 2바이트
      byte bufLdr[2];
      bufLdr[0] = (lidarDistance >> 8) & 0xFF;  // 상위 8비트
      bufLdr[1] = lidarDistance & 0xFF;         // 하위 8비트
      if (CAN.sendMsgBuf(CAN_ID_LIDAR, 0, 2, bufLdr) == CAN_OK) {
        Serial.print("[CAN TX] ID=0x02, Data=");
        for (int i = 0; i < 2; i++) {
          if (bufLdr[i] < 0x10) Serial.print('0');
          Serial.print(bufLdr[i], HEX);
          Serial.print(' ');
        }
        Serial.print(" | distance=");
        Serial.print(lidarDistance);
        Serial.println(" mm");
      } else {
        Serial.println("[오류] LiDAR CAN 전송 실패");
      }

      lineBuffer = "";  // 버퍼 초기화
      continue;
    }

    // ── 4) 그 외 문자 무시 ──
  }
}
