# control.py

import serial
import keyboard
import time
from lidar_processor import LidarProcessor1D  # 1-D 칼만 필터 클래스

PORT_BT = "COM3"   # HC-06 연결된 PC측 COM 포트
BAUD_BT = 9600     # HC-06 기본 통신 속도
DEBOUNCE_DELAY = 0.05       # 키 입력 디바운싱(50ms)q
DIST_TX_INTERVAL = 0.5      # 라이다 거리 전송 주기 (0.5초 → 2Hz)

# HC-06(또는 Arduino)와 직렬 연결
ser = serial.Serial(PORT_BT, BAUD_BT, timeout=0.1)
time.sleep(2)  # HC-06 연결 안정화 대기

print("▶ Q/W/E/S 속도 제어 (Q:30km, W:60km, E:100km, S:정지)  |  Esc 종료")
print("▶ 1-D 칼만 필터링된 라이다 거리 (정수 mqwewqwqsm) → HC-06 송신 및 터미널 출력\n")

# 1-D LidarProcessor 
lp = LidarProcessor1D(
    port="COM5",
    angle_range=(170, 191),   # 전방 20도 사용
    fps=10,                 # 10 Hz 스캔
    win_mean=5,             # 최근 5프레임 이동평균
    q_var=100.0,            # 프로세스 잡음 분산 (±10 mm)²
    r_var=400.0             # 관측 잡음 분산 (±20 mm)²
) 
lp.start()

prev_keys = {'q': False, 'w': False, 'e': False, 's': False}

last_dist_tx = 0
prev_dist_mm = None  # 정수 mm으로 저장

try:
    while True:
        now = time.time()

        # ── 속도 제어(Q/W/E/S) ─────────────────────
        speed_map = {
            'q': ("30 km/h",  b'q'),
            'w': ("60 km/h",  b'w'),
            'e': ("100 km/h", b'e'),
            's': ("0 km/h (정지)", b's'),
        }
        for key, (label, msg_byte) in speed_map.items():
            now_k = keyboard.is_pressed(key)
            if now_k and not prev_keys[key]:
                ser.write(msg_byte)
                print(f"→ {key.upper()} : {label}")
                time.sleep(DEBOUNCE_DELAY)
            prev_keys[key] = now_k

        # ── 1-D 칼만 필터링된 라이다 거리 전송 ───
        dist = lp.get_distance()
        if dist is not None:
            # 정수 mm 단위로 반올림
            dist_mm = int(round(dist))
            # 0.5초 주기 경과 시 전송만
            if (now - last_dist_tx) >= DIST_TX_INTERVAL:
                prev_dist_mm = dist_mm
                last_dist_tx = now
                # 숫자만, 개행문자 포함
                msg = f"{dist_mm}\n"
                ser.write(msg.encode())
                print(f"→ 전송: {msg.strip()}")  # 예: "123"

        # ── ESC 누르면 종료 ─────────────────────────
        if keyboard.is_pressed('esc'):
            break

        # 짧은 대기 (CPU 점유 최소화)
        time.sleep(0.001)

except KeyboardInterrupt:
    pass

finally:
    lp.stop()    # LidarProcessor 스레드 종료
    ser.close()  # HC-06 시리얼 닫기
    print("\n프로그램 종료")  