import sys, time, numpy as np
import matplotlib.pyplot as plt
from collections import deque
from filterpy.kalman import KalmanFilter
import Lidar_functions

# ── 사용자 파라미터 ──────────────────────────────────
PORT        = "COM5"
ANGLE_RANGE = range(170, 191)
FPS         = 15
DT          = 1.0 / FPS
WIN_MEAN    = 5

Q1_VAR  = 100.
R1_VAR  = 400.

PLOT_WINDOW = 30.

# EMA, Median Filter 파라미터
ALPHA = 0.2         # EMA 필터 세기 (0.1~0.3)
MED_WIN = 5         # Median 필터 윈도우

# ── LiDAR 연결 ──────────────────────────────────────
lidar = Lidar_functions.YdLidarX4(PORT)
if not lidar.Connect():
    sys.exit("❌ LiDAR 연결 실패")
gen = lidar.StartScanning()
print("✅ LiDAR 연결 ─ 그래프 창 닫거나 Ctrl+C 로 종료")

# ── 1-D 칼만 초기화 ───────────────────────────
kf1 = KalmanFilter(dim_x=1, dim_z=1)
kf1.F = kf1.H = np.array([[1.]])
kf1.Q, kf1.R = np.array([[Q1_VAR]]), np.array([[R1_VAR]])
kf1.x = np.array([[0.]])
kf1.P *= 1e4

# ── Matplotlib 실시간 선 그래프 ─────────────────────
plt.style.use('seaborn-v0_8-darkgrid')
fig, ax = plt.subplots(figsize=(10, 4))
lines = {
    "raw": ax.plot([], [], '.',  color='black', alpha=.3, label='Raw')[0],
    "avg": ax.plot([], [], '-',  color='tab:blue',  lw=1.5, label=f'Moving Avg({WIN_MEAN})')[0],
    "ema": ax.plot([], [], '-',  color='orange', lw=1.5, label=f'EMA({ALPHA})')[0],
    "med": ax.plot([], [], '-',  color='purple', lw=1.5, label=f'Median({MED_WIN})')[0],
    "k1" : ax.plot([], [], '-',  color='tab:green', label='Kalman 1-D')[0],
}
ax.set_xlabel("Time (s)")
ax.set_ylabel("Distance (mm)")
ax.legend()
plt.tight_layout(); plt.pause(0.01)

# ── 데이터 버퍼 ─────────────────────────────────────
t_hist, raw_hist, avg_hist, ema_hist, med_hist, k1_hist = [], [], [], [], [], []
buf_mean = deque(maxlen=WIN_MEAN)
buf_med = deque(maxlen=MED_WIN)
ema_prev = None

# ── 루프 ───────────────────────────────────────────
t0 = time.time()
try:
    while True:
        frame = next(gen)
        d_list = [d for a, d in frame.items()
                  if a in ANGLE_RANGE and d > 0]
        if not d_list:
            continue

        now   = time.time() - t0
        d_raw = float(sum(d_list) / len(d_list))

        # 이동 평균
        buf_mean.append(d_raw)
        d_avg = float(sum(buf_mean) / len(buf_mean))

        # EMA (저역통과 필터)
        if ema_prev is None:
            d_ema = d_raw
        else:
            d_ema = ALPHA * d_raw + (1 - ALPHA) * ema_prev
        ema_prev = d_ema

        # Median (중위값 필터)
        buf_med.append(d_raw)
        d_med = np.median(buf_med)

        # 1-D 칼만
        kf1.predict(); kf1.update([[d_raw]])
        d_k1 = float(kf1.x[0])

        # 버퍼 push
        t_hist.append(now)
        raw_hist.append(d_raw)
        avg_hist.append(d_avg)
        ema_hist.append(d_ema)
        med_hist.append(d_med)
        k1_hist.append(d_k1)

        # 오래된 샘플 제거
        while t_hist and now - t_hist[0] > PLOT_WINDOW:
            t_hist.pop(0); raw_hist.pop(0); avg_hist.pop(0)
            ema_hist.pop(0); med_hist.pop(0); k1_hist.pop(0)

        # 그래프 업데이트
        lines["raw"].set_data(t_hist, raw_hist)
        lines["avg"].set_data(t_hist, avg_hist)
        lines["ema"].set_data(t_hist, ema_hist)
        lines["med"].set_data(t_hist, med_hist)
        lines["k1"].set_data(t_hist, k1_hist)

        ax.set_xlim(max(0, now - PLOT_WINDOW), now)
        ymin = min(raw_hist) * 0.9
        ymax = min(max(raw_hist) * 1.1, 1500)  # 1500mm를 넘지 않게 제한!
        ax.set_ylim(ymin, ymax)
        plt.pause(1.0 / FPS)

except KeyboardInterrupt:
    print("\n⛔ 수동 종료")
finally:
    lidar.StopScanning(); lidar.Disconnect()
    print("🔌 LiDAR 연결 해제 완료")
