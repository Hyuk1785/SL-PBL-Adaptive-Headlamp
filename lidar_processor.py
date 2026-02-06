# 이동평균 필터 + kalman 필터

import sys
import time
import threading
import numpy as np
from collections import deque
from filterpy.kalman import KalmanFilter
import Lidar_functions  # YDLIDAR Python 래퍼

class LidarProcessor1D:
    """
    YDLIDAR X4 Pro → 1-D Kalman 필터 → 최신 거리값(소수점 한 자리) 저장
    start() 호출 시 백그라운드 스레드에서 거리값을 계속 갱신
    get_distance() 호출하면 현재 필터링된 값 반환 (없으면 None)
    stop() 호출 시 스레드 종료
    """

    def __init__(self,
                 port="COM12",
                 angle_range=(150, 210),
                 fps=15,
                 win_mean=5,
                 q_var=400.,
                 r_var=150.**2):
        # 사용자 파라미터
        self.PORT = port
        self.ANGLE_RANGE = range(angle_range[0], angle_range[1] + 1)
        self.FPS = fps
        self.DT = 1.0 / fps
        self.WIN_MEAN = win_mean

        # 1-D 칼만 필터 초기화 (상태: 거리 x)
        self.kf1 = KalmanFilter(dim_x=1, dim_z=1)
        self.kf1.F = np.array([[1.]])  # 상태전이
        self.kf1.H = np.array([[1.]])  # 관측 매핑
        self.kf1.Q = np.array([[q_var]])      # 프로세스 잡음 분산
        self.kf1.R = np.array([[r_var]])      # 관측 잡음 분산
        self.kf1.x = np.array([[0.]])         # 초기 상태
        self.kf1.P *= 1e4                     # 초기 공분산 크게

        # 이동평균 버퍼 (원한다면 사용)
        self.buf_mean = deque(maxlen=self.WIN_MEAN)

        # 최신 필터링된 거리값 (None 또는 float)
        self.latest = None

        # 스레드 제어 변수
        self._stop_flag = False
        self.thread = None

    def start(self):
        """
        백그라운드 스레드에서 LiDAR → 이동평균(optional) → 1-D 칼만 → self.latest 갱신
        """
        if self.thread and self.thread.is_alive():
            return  # 이미 실행 중이면 무시

        # LiDAR 연결
        self.lidar = Lidar_functions.YdLidarX4(self.PORT)
        if not self.lidar.Connect():
            raise RuntimeError("❌ LiDAR 연결 실패: 포트 확인 필요")
        self.gen = self.lidar.StartScanning()
        time.sleep(0.5)  # 안정화 대기

        # 스레드 생성·시작
        self._stop_flag = False
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    def _run(self):
        """
        LiDAR 데이터를 실시간으로 읽어들여 1-D 칼만 필터 적용 후 self.latest 에 저장
        """
        try:
            while not self._stop_flag:
                frame = next(self.gen)  # {angle: dist_mm}
                d_list = [d for a, d in frame.items()
                          if (a in self.ANGLE_RANGE and d > 0)]
                if not d_list:
                    time.sleep(self.DT)
                    continue

                # raw 거리 (여러 각도 구간 평균)
                d_raw = float(sum(d_list) / len(d_list))

                self.buf_mean.append(d_raw)
                if self.WIN_MEAN > 1:
                    d_avg = float(sum(self.buf_mean) / len(self.buf_mean))
                    self.kf1.update([[d_avg]])      # ← 이동평균을 칼만에 입력
                else:
                    self.kf1.update([[d_raw]])      # ← raw값 그대로 입력

                # 1-D 칼만 필터 예측 + 업데이트
                self.kf1.predict()
                self.kf1.update([[d_raw]])
                d_k1 = float(self.kf1.x[0])

                # 최신거리 저장 (소수점 한 자리)
                self.latest = round(d_k1, 1)

                time.sleep(self.DT)

        except StopIteration:
            pass
        finally:
            self.lidar.StopScanning()
            self.lidar.Disconnect()

    def get_distance(self):
        """
        최신 필터링된 거리값(소수점 1자리) 반환. 없으면 None
        """
        return self.latest

    def stop(self):
        """
        스레드 종료
        """
        self._stop_flag = True
        if self.thread:
            self.thread.join(timeout=1.0)
            self.thread = None 