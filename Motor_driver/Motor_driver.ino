#include <SoftwareSerial.h>
SoftwareSerial BT(7, 8);    // RX=7, TX=8: HC-06 TX→7, HC-06 RX←8
SoftwareSerial LINK(-1, 3); // LINK: TX 안 쓰고 RX만 핀 3 사용

/* Motor A(앞바퀴) */
const int motor_power_A     = 10;
const int motor_direction_A = 12;
/* Motor B(뒷바퀴) */
const int motor_power_B     = 11;
const int motor_direction_B = 13;

/* 속도(전진)값: q → 30km/h, w → 60km/h, e → 100km/h, s → 0km/h(정지) */
byte pwmVal = 0;
char lastCmd = '\0';

// ──── 숫자로 들어온 LiDAR 거리값 수집 버퍼 ────
String lineBuffer = "";

void setup() {
  Serial.begin(9600);   // 시리얼 모니터 출력 (거리값 등 확인용)
  BT.begin(9600);       // HC-06과 통신 속도 9600
  LINK.begin(9600);     // 다른 아두이노와 통신할 LINK 포트도 9600

  pinMode(motor_direction_A, OUTPUT);
  pinMode(motor_direction_B, OUTPUT);
  // 초기에는 정지 상태
  analogWrite(motor_power_A, 0);
  analogWrite(motor_power_B, 0);
}

void loop() {
  while (BT.available()) {
    char c = BT.read();
    char up = toupper(c);

    // ── 1) 속도 명령(q/w/e/s) 처리 ──
    if ((up == 'Q' || up == 'W' || up == 'E' || up == 'S') && lineBuffer.length() == 0) {
      if (up != lastCmd) {
        lastCmd = up;
        LINK.write(up);  // 속도 명령을 LINK로 전달

        switch (up) {
          case 'Q':
            pwmVal = 77;   // 30 km/h
            forward();
            Serial.println("속도 30 km/h");
            break;

          case 'W':
            pwmVal = 153;  // 60 km/h
            forward();
            Serial.println("속도 60 km/h");
            break;

          case 'E':
            pwmVal = 255;  // 100 km/h
            forward();
            Serial.println("속도 100 km/h");
            break;

          case 'S':
            pwmVal = 0;    // 정지
            stop();
            Serial.println("속도 0 km/h (정지)");
            break;
        }
      }
      continue;
    }

    // ── 2) 숫자(0~9)로 LiDAR 거리값 수집 ──
    if (c >= '0' && c <= '9') {
      lineBuffer += c;
      // 버퍼가 너무 길어지면 초기화
      if (lineBuffer.length() > 8) {
        lineBuffer = "";
      }
      continue;
    }

    // ── 3) 개행(\n 또는 \r)이 들어오면 “한 줄” 완성 → 거리 출력 ──
    if ((c == '\n' || c == '\r') && lineBuffer.length() > 0) {
      Serial.print("거리값 수신: ");
      Serial.print(lineBuffer);
      Serial.println(" mm");
      // LINK로 거리값 전달 (개행 없이)
      LINK.print(lineBuffer);
      LINK.print("\n");
      lineBuffer = "";
      continue;
    }

    // ── 4) 기타 문자는 무시 ──
  }
}

// ────── 모터 제어 함수 ──────
void forward() {
  // 항상 전진: A축 LOW, B축 HIGH로 방향 설정
  digitalWrite(motor_direction_A, LOW);
  digitalWrite(motor_direction_B, HIGH);
  analogWrite(motor_power_A, pwmVal);
  analogWrite(motor_power_B, pwmVal);
}

void backward() {
  // (사용 안 함: 항상 전진)
}

void stop() {
  // 정지: PWM을 0으로
  analogWrite(motor_power_A, 0);
  analogWrite(motor_power_B, 0);
}
