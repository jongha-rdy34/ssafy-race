# 제출본 (claude) - 시작점: bot_python/KJHver/my_car_KJHver.py (커밋 d182f21)
from DrivingInterface.drive_controller import DrivingController
import math
import numpy as np


class DrivingClient(DrivingController):
    def __init__(self):
        # =========================================================== #
        #  Area for member variables =============================== #
        # =========================================================== #
        # Editing area starts from here
        #

        self.is_debug = False

        # api or keyboard
        self.enable_api_control = True # True(Controlled by code) /False(Controlled by keyboard)
        super().set_enable_api_control(self.enable_api_control)

        # ---------------- 튜닝 상수 (KJH ver) ---------------- #
        # 속도
        self.MAX_SPEED = 200.0          # 직선 최고 목표 속도 (km/h) (150은 기어 한계 아님, claude-40에서 181km/h 확인)
                                        # (12/21: 170 -> 200. claude-pc-13: 최고 204km/h, 8~10% 직선 -0.6초, 198.5초)
        self.MIN_CORNER_SPEED = 45.0    # 아무리 급한 코너라도 이 이하로는 목표를 잡지 않음
        self.HAIRPIN_TURN = 28.0        # 10m 한 구간에서 이 각도 넘게 꺾이면 헤어핀 (도)
                                        # (999(끔) -> 28, 단 장애물이 출구 바깥쪽에 있을 때만: claude-pc-17-v2·19 18.5%·35.8%,
                                        #  pc-13 98.5%에서 steer 1.0 포화로 출구 바깥으로 3~5m 밀려 45km/h 감속·이탈.
                                        #  목표 차선 여유를 2m 더 줘도 그대로 밀림. 안쪽 장애물까지 감속한 pc-18은 200.5초)
        self.HAIRPIN_GRIP = 20.0        # 장애물 근처 헤어핀 허용 횡가속도 (m/s^2) (13 -> 20: 감속 폭을 작게)
        self.HAIRPIN_OBS_DIST = 120.0   # 이 거리 안의 장애물만 본다 (m)
        self.HAIRPIN_EXIT = 50.0        # 헤어핀 구간 시작부터 이 거리 안에 장애물이 있으면 감속 (m)
        self.CORNER_GRIP = 16.0         # 코너 허용 횡가속도 (m/s^2). 클수록 코너를 빨리 돈다
        self.FAST_CORNER_GRIP = 24.0    # 완만한 코너(반경 FAST_CORNER_RADIUS 이상)의 허용 횡가속도 (m/s^2)
        self.FAST_CORNER_RADIUS = 40.0  # (claude-pc-20: 헤어핀은 steer 1.0 포화, 완만한 코너는 포화 없이 감속)
        self.FAST_CORNER_OBS_BEFORE = 30.0  # 코너 지점 앞 이 거리 ~ 뒤 AFTER 거리 안에 장애물이 있으면 기본 grip (m)
        self.FAST_CORNER_OBS_AFTER = 60.0   # (claude-pc-21: 모든 완만한 코너에 20을 쓰면 78.8·95.1% 장애물 충돌)
        self.CLEAR_BRAKE_DECEL = 15.0   # 차~코너 뒤 AFTER m 안에 장애물이 없을 때 감속 계획 감속도 (m/s^2)
                                        # (claude-pc-15: 모든 곳에 13을 쓰면 33.6·95.4% 장애물 충돌)
        self.CLEAR_BRAKE_OBS_BEFORE = 40.0  # 코너보다 이보다 더 앞에 있는 장애물은 무시 (m)
        self.BRAKE_DECEL = 12.0         # 감속 계획에 쓰는 감속도 (m/s^2). 작을수록 일찍 브레이크 (claude-05 로그: brake 1.0에서 실제 약 13)
                                        # (12/21 싸피 PC 기준 주행: 감속 구간 대부분이 brake 1.0으로 끝까지 밟음 -> 10은 여유가 남아 12로)
        self.SPEED_DEADBAND = 4.0       # 목표 속도와 이 정도 차이 안에서는 반 스로틀 유지
        self.BRAKE_GAIN = 1.0 / 12.0    # (현재속도-목표속도) 1km/h당 brake 증가량
                                        # (claude-35 68.1%: 1/25로는 brake 0.25~0.8에 그쳐 헤어핀 내내 계획보다 15km/h 빠름)

        # 조향
        self.LATERAL_GAIN_DEG = 1.0     # 목표 차선까지 횡오차를 각도로 바꿀 때 배율
        self.MAX_LATERAL_DEG = 25.0     # 횡오차 보정 각도 상한
        self.AVOID_MAX_LATERAL_DEG = 40.0   # 장애물 회피 중 횡오차 보정 각도 상한
        self.AVOID_LOOKAHEAD_RATIO = 0.5    # 회피 중 lookahead = 장애물 거리 x 이 값
        self.AVOID_LOOKAHEAD_MIN = 6.0
        self.AVOID_LOOK_MIN_SEC = 0.6       # 회피 중에도 lookahead는 속도(m/s) x 이 시간 이상
        self.AVOID_LATERAL_DROP = 0.4       # 60km/h 초과 1km/h당 회피 상한을 줄이는 각도 (110km/h면 20도)
        self.TIGHT_GAP = 1.0                # 필요 간격보다 이만큼 이상 여유가 있으면 추가 비용 없음 (m)
        self.TIGHT_GAP_COST = 4.0
        self.STEER_DIV_BASE = 20.0      # steer 나눗수 = BASE + 속도 x PER_KMH (60km/h에서 35, 150km/h에서 57.5)
        self.STEER_DIV_PER_KMH = 0.25
        self.STEER_DIV_MIN = 30.0
        self.STEER_DIV_MAX = 75.0
        self.STEER_HIGH_SPEED = 100.0   # 이 속도부터 나눗수를 더 키움 (100km/h:45 -> 150km/h:70)
        self.STEER_DIV_HIGH_SLOPE = 0.25
        self.YAW_DAMP = 2.0             # 진행 각도 변화량(도/틱) x 이 값만큼 반대로 보정 (도)
        self.PP_LOOK_SEC = 1.0          # pure pursuit 목표점 거리 = 속도(m/s) x 이 시간
        self.PP_LOOK_MIN = 8.0
        self.PP_LOOK_MAX = 45.0
        self.PP_S0 = 6.0                # 곡률 -> 조향 배율 = S0 + SV x 속도(km/h)
        self.PP_SV = 0.1                # (직선에서 예전 조향과 같은 세기. 속도^2 회귀값은 고속에서 2배 세서 claude-03에서 +-7m 진동)
        self.PP_DAMP = 0.035            # 진행 각도 변화 1도/틱당 줄이는 조향
        self.PP_DAMP_REF_SPEED = 100.0  # 이 속도 위에서는 감쇠 x (속도/이값)^2
        self.PP_DAMP_STRAIGHT_DEG = 8.0 # 60m 안 도로 꺾임이 이 각도 미만인 직선에서만 (도)
        self.LAT_SPEED_MAX = 6.0        # 옆으로 옮길 때 횡속도 상한 (m/s). 각도 상한 = asin(이 값/속도)
                                        # (claude-09 9.8%: 148km/h에서 17도로 비키다 좌우로 흔들려 충돌)

        # 통과 방향을 시간으로 고르기 (LJA): 차선 계획(DP)은 옆으로 덜 움직이는 쪽을 고를 뿐 감속은 모른다.
        #  멀리 있는 장애물의 좌/우 조합마다 곡률 최소 경로의 통과 시간을 계산해, 충분히 빠른 조합이 있으면 그 방향으로 민다
        #  (LJA-b10 61.2%: 왼쪽으로 가던 차가 -4.24 장애물을 오른쪽으로 지나려고 되돌아오며 170 -> 42km/h)
        self.SIDE_TIME_ON = True
        self.SIDE_TIME_GAIN = 0.5       # 이만큼 이상 빨라질 때만 바꾼다 (초)
        self.SIDE_TIME_MIN = 60.0       # 이보다 가까운 장애물의 방향은 바꾸지 않는다 (m)
        self.SIDE_TIME_MAX = 150.0      # 이 거리까지의 장애물을 본다 (m)
        self.SIDE_TIME_COST = 40.0      # 고른 방향의 반대쪽 비용
        self.SIDE_TIME_GRIP = 14.0      # 시간 계산에 쓰는 횡가속도 (m/s^2)
        self.SIDE_TIME_TURN = 38.0      # 장애물 20m 뒤까지 20m 동안 이 각도 이상 꺾이는 급코너가 있으면 바꾸지 않는다 (도)
        self.SIDE_TIME_END = 0.0        # 끝 속도 1m/s를 몇 초로 칠지
        self.SIDE_TIME_N = 4            # 조합에 넣는 구간 수

        # 조향 지연 보상 (LJA): 지금 준 조향은 약 2틱 뒤부터 천천히 듣는다. 그때의 차 위치·방향을 예측해 거기서 조향을 정한다
        #  (LJA-b09 29.3%: 170km/h 완만한 우코너에서 조향이 늦어 1초 동안 2.8m 밀려 장애물 충돌)
        #  차 반응 모델은 주행 로그에서 맞춤: 4틱(0.44초) 뒤 진행 방향 예측 오차 0.6~1.7도 (맞출 때 안 쓴 로그 기준)
        self.LAG_ON = True
        self.LAG_TICKS = 2              # 예측하는 틱 수
        self.LAG_DAMP = 1.0             # 예측을 쓸 때 기존 감쇠(PP_DAMP)에 곱하는 비율
        self.LAG_V0 = 60.0              # 이 속도부터 예측을 섞기 시작해 (km/h)
        self.LAG_V1 = 100.0             # 이 속도에서 전부 적용
        self.LAG_V = [75.0, 105.0, 135.0, 162.0]        # 반응 모델의 속도 (km/h)
        self.LAG_RHO = [0.65, 0.70, 0.75, 0.85]         # 틱마다 남는 회전 속도 비율
        self.LAG_RATE = [10.0, 11.0, 12.0, 17.0]        # 조향 1.0을 유지할 때 회전 속도 (도/틱)
        self.LAG_ACC = 21.0             # 타이어가 버티는 횡가속도 (m/s^2)
        self.LAG_DT = 0.11              # 제어 주기 (초)

        # 주행 라인
        self.EDGE_MARGIN = 4.0          # 도로 가장자리(페널티 경계)에서 이만큼 안쪽까지만 사용 (m). 2.5는 가드레일 접촉
        self.CORNER_LINE_GAIN = 0.06    # 코너 각도 1도당 안쪽으로 붙는 거리 (m)
        self.CORNER_LINE_MAX = 4.0      # 코너 안쪽으로 붙는 최대 거리 (m)

        # 장애물 회피
        self.OBS_HALF_WIDTH = 1.0       # 장애물 절반 폭 (m), 문서 기준 폭 2m
        self.CAR_HALF_WIDTH = 1.25      # 차 절반 폭 (m), half_road_limit 정의 기준
        self.OBS_MARGIN = 1.2           # 추가 여유 간격 (m)
        self.LANE_MOVE_COST = 1.0       # 현재 위치에서 멀어지는 만큼의 비용
        self.LANE_BASE_COST = 0.5       # 기본 주행 라인에서 멀어지는 만큼의 비용
        self.CROSS_DIST = 40.0          # 이 거리 안의 장애물 앞은 가로지르지 않으려 함 (m)
        self.CROSS_COST = 20.0
        self.COMMIT_COST = 60.0         # 정한 통과 방향을 뒤집는 비용 (claude-08 12.7%: 16m 앞에서 뒤집어 충돌)
        self.PATH_SLOW_DIST = 50.0      # 현재 진로에 장애물이 이 거리 안에 있으면 감속 (m)
        self.PATH_SLOW_BASE = 25.0      # 그때 목표 속도 = BASE + 거리 x PER_M (km/h)
        self.PATH_SLOW_PER_M = 1.5
        self.PATH_AVOID_DEG = 20.0      # 비킬 수 있는지 계산할 때 가정하는 회피 각도 (도)
        self.PATH_REACT_SEC = 0.5       # 반응 시간 (초)
        self.PATH_BRAKE_MARGIN = 0.4    # 감속 판단용 여유 간격 (m). 차선 계획(OBS_MARGIN 1.2)보다 작게
                                        # (claude-10 35.9%: 여유 간격 안으로 0.15m 들어왔다고 39km/h까지 감속)
        # 계획 차선에서 충분히 먼 장애물은 코너 감속에서 뺀다 (LJA). 코너에서 차가 밀리는 바깥쪽은 더 넓게 본다
        self.FAR_OBS_CORNER = True      # 완만한 코너 grip·감속도 판단에 적용
        self.FAR_OBS_AVOID = True       # 코너 안 장애물 65km/h 감속(CORNER_OBS_SPEED)에 적용
        self.FAR_OBS_INSIDE = 5.0       # 장애물이 코너 안쪽일 때 필요한 중심 간격 (m)
        self.FAR_OBS_OUTSIDE = 7.0      # 장애물이 코너 바깥쪽일 때 필요한 중심 간격 (m)
        self.PATH_GRAZE = 0.25          # 감속 판단용 여유 간격에 이만큼 이하로 걸치면 감속하지 않음 (m). 실제 접촉까지 0.15m 이상 남음
                                        # (LJA-b04 78.47%: 0.22m 걸쳤다고 94 -> 70km/h 급제동, 약 1초 손실)
        self.CORNER_OBS_DIST = 80.0     # 이 거리 안 장애물까지 도로가 크게 꺾이면 감속 (m)
        self.CORNER_OBS_BUFFER = 10.0   # 장애물 이만큼 앞에서 CORNER_OBS_SPEED가 되도록 (m)
        self.CORNER_OBS_DECEL = 10.0    # 그 감속 계획의 감속도 (m/s^2). 일반 코너(10)보다 일찍 감속
                                        # (claude-34 64.9%: 108km/h로 진입, 감속이 계획보다 15km/h 늦어 바깥 장애물 충돌)
        self.CORNER_OBS_TURN = 20.0     # '크게 꺾임' 기준 (도) (claude-14 60.5%: 23도 꺾인 코너 안 장애물을 138km/h로 진입)
        self.CORNER_OBS_SPEED = 65.0    # 그때 목표 속도 상한 (km/h)
                                        # (55 -> 65 재시도: claude-pc-04는 60~80%에서 1초 얻고 33.6% 충돌. 33%는 lead_target으로 해결.
                                        #  claude-pc-12 61.0%: 코너 안 -4.2 장애물 앞에서 89 -> 48km/h)
        self.BIG_SHIFT = 4.0            # 목표 차선까지 이 이상 비켜야 하면 감속 (m)
        self.BIG_SHIFT_TURN_DEG = 15.0  # 단, 50m 안에서 도로가 이 각도 이상 꺾일 때(코너 근처)만 (도)
                                        # (claude-pc-02-v2 15.3·16.6%: 직선 지그재그에서 59m·55m 앞 장애물을 4.4·4.9m 비키려다
                                        #  85km/h 상한으로 104 -> 89km/h 두 번 brake 1.0, 1.5초 손실.
                                        #  BIG_SHIFT 7로 아예 끈 claude-pc-07은 35.9% 88도 헤어핀 출구에서 71km/h로 과회전해
                                        #  Cylinder59_25 충돌 -> 코너 근처에서는 그대로 두고 직선에서만 끈다)
        self.BIG_SHIFT_SPEED = 85.0
        # 급코너를 돌면서 바깥쪽 차선으로 나가야 하면 거리와 상관없이 미리 감속 (LJA)
        # (LJA-b06 64.75%: 옮길 거리가 3.9m라 BIG_SHIFT 4.0에 안 걸려 90km/h로 진입, -14.5m까지 도로 이탈.
        #  걸렸던 이전 주행들도 같은 곳에서 10.8~12.05m로 페널티 경계 12.25m 직전)
        self.OUT_LANE_ON = True
        self.OUT_LANE_TURN = 38.0       # 20m 동안 이 각도 이상 꺾이면 급코너 (도)
        self.OUT_LANE_MIN = 4.0         # 계획 차선이 코너 바깥쪽으로 이 이상 (m)
        self.OUT_LANE_DIST = 60.0       # 급코너 시작부터 이 거리 안 장애물의 계획 차선을 본다 (m)
        self.OUT_LANE_SPEED = 75.0      # 급코너에 들어갈 때 속도 (km/h)
        self.OBS_RANGE_MIN = 30.0       # 장애물을 보기 시작하는 최소 거리 (m)
        self.OBS_RANGE_MAX = 150.0      # 장애물을 보는 최대 거리 (m)
        self.OBS_RANGE_SEC = 3.5        # 속도(m/s) x 이 시간만큼 앞까지 장애물을 본다
        self.LANE_STEP = 0.5            # 후보 차선 간격 (m)
        self.LANE_HOLD_COST = 0.5       # 직전 목표 차선을 유지하려는 가중치 (흔들림 방지)
        self.OBS_SPEED_CAP = 90.0       # 피할 공간이 없을 때 목표 속도 상한 (km/h)
        self.STATION_GAP = 8.0          # 이 거리 안에 붙은 장애물은 한 구간으로 묶어 동시에 피함 (m)
        self.MAX_STATIONS = 5           # 계획에 넣는 구간 수
        self.PLAN_SHIFT_DEG = 14.0      # 구간 사이 옆으로 옮길 수 있다고 보는 각도 (도)
        self.PLAN_FIRST_SLACK = 2.0     # 첫 구간까지 거리에 더하는 여유 (m)
        self.SHIFT_OVER_COST = 6.0      # 가능한 횡이동을 넘는 1m당 비용
        self.BLOCK_COST = 100.0         # 장애물과 겹치는 차선 비용
        self.BLOCK_COST_PER_M = 20.0
        self.INSIDE_TURN_DEG = 50.0     # 장애물 직전에 이만큼 꺾이는 급코너면 (도)
        self.INSIDE_TURN_SPAN = 40.0    # 장애물 직전 이 거리 동안의 꺾임을 본다 (m)
        self.INSIDE_PASS_COST = 40.0    # 그 코너 안쪽으로 장애물을 지나가는 비용
        self.EXIT_OBS_MARGIN = 1.0      # 그런 급코너 직후 장애물은 여유 간격을 이만큼 더 (m)
                                        # (claude-pc-16 35.9%: 88도 헤어핀 출구에서 목표 1.8(여유 약 1m)보다 2.2m 더 밀려
                                        #  -2.6 장애물 앞 66 -> 40km/h. 같은 곳 Cylinder59_25 충돌이 pc-07·10에서 반복)
        self.SIDE_KEEP_COST = 3.0       # 지금 차가 있는 쪽의 반대편으로 장애물을 지나가는 비용
        self.SIDE_KEEP_DIST = 60.0      # 이 거리 안 장애물에만 (m)
                                        # (claude-pc-26-v2 65.5%: 차 -5.0, 장애물 -4.08 왼쪽 통과(-8.25)와 오른쪽(0.25) 비용이 비슷해
                                        #  37m 앞에서 오른쪽으로 뒤집혀 장애물 앞을 가로지르며 90 -> 68km/h, 0.7초 손실)
        self.PLAN_FLIP_COST = 8.0       # 계획에서 정한 장애물 통과 방향(좌/우)을 바꾸는 비용
        self.PLAN_FLIP_DIST = 45.0      # 이 거리 안 장애물에서 정한 방향만 기억하고 적용 (m)
                                        # (claude-pc-28-v2 65.4%: 차가 -4.33으로 -4.08 장애물과 일직선일 때 43m 앞에서 왼쪽(-8.25)
                                        #  계획이 오른쪽(0.25)으로 뒤집혀 90 -> 64km/h, 1초 손실. 60m로 둔 pc-29는 80% 먼 거리에서
                                        #  정한 바깥(8.25) 통과를 고집해 벽 접촉)
        self.LEAD_MAX_FRAC = 1.0        # 다음 구간 차선을 미리 따라가는 최대 비율
                                        # (claude-pc-10-v2·11 33.4%: 조향이 첫 구간 차선(0.8)만 보다가 6.9 장애물을 지난 뒤
                                        #  11m 앞 1.92 장애물을 위해 -1.8로 꺾어 76 -> 27~30km/h 감속. 기준 주행도 같은 감속)

        # 레이싱 라인 (LJA): 앞 LINE_CLEAR_DIST m 안에 장애물이 없으면 전방 200m 중앙선에서 곡률 최소 경로를
        #  QP로 풀어 조향·속도 기준으로 쓴다 (1221_203sec에서 가져옴. 거기서는 장애물 구간에서 손해, 코너를 넓게 도는 구간에서 이득)
        self.LINE_ON = True
        self.LINE_CLEAR_DIST = 80.0     # 이 거리 안에 장애물이 없을 때만 레이싱 라인 (m). 장애물을 보는 거리(OBS_RANGE_MAX)와 같게
        self.LINE_SWITCH_PAD = 30.0     # 기존 방식으로 바뀌는 지점보다 이만큼 앞 코너부터 기존 속도 계산을 상한으로 (m). 코너 판단 창 30m
        self.LINE_DS = 5.0              # 경로 점 간격 (m)
        self.LINE_EDGE = 0.5            # 레이싱 라인은 lane_limit보다 이만큼 안쪽까지만 (m). pure pursuit가 안쪽을 깎는 여유
        self.LINE_HEAD_W = 0.0          # 경로 시작 방향을 차 진행 방향에 맞추는 가중치
        self.LINE_REG = 0.001           # 직선에서 해가 하나로 정해지도록 중앙 쪽으로 아주 약하게 당김
        self.LINE_QP_ITERS = 30         # 경계 제약 QP(active set) 반복 상한
        # 장애물 통과 라인 (LJA): 차선 계획이 정한 통과 방향을 지키면서 여러 장애물을 한 번에 지나는 곡률 최소 경로
        self.GATE_ON = True
        self.GATE_STRAIGHT_DEG = 15.0   # 첫 장애물 GATE_STRAIGHT_PAST m 뒤까지 도로 꺾임이 이 각도 이하인 직선에서만 (도)
        self.GATE_STRAIGHT_PAST = 15.0
        self.GATE_MARGIN = 1.0          # 장애물 옆 여유 간격 (m). 차 폭·장애물 폭은 따로 더함
        self.GATE_PRE = 15.0            # 장애물 이만큼 앞부터 (m)
        self.GATE_POST = 5.0            # 장애물 이만큼 뒤까지 간격 유지 (m)
        self.GATE_REG = 1e-6            # 중앙으로 당기는 힘. LINE_REG(0.001)는 직선에서 너무 세서 장애물 직전에야 비킴
        self.GATE_GAIN = 0.0            # 고속 조향 보정 비율. 0 = 기존 배율, 1 = 로그에서 잰 차 반응(GATE_KAPPA)의 역수
        self.GATE_KAPPA_V = [50.0, 70.0, 90.0, 115.0, 150.0, 190.0]         # 속도 (km/h)
        self.GATE_KAPPA = [0.090, 0.076, 0.060, 0.046, 0.032, 0.022]        # 조향 1.0일 때 곡률 (1/m), 주행 로그에서 맞춤
                                        # (LJA-b08: 1.0은 과조향. 고속에서 차는 약한 게 아니라 늦게 반응해 11.5·29.5%에서 휘청여 충돌 -> 0)
        self.GATE_OBS_TURN = 20.0       # 통과 라인을 쓸 때는 장애물까지 도로가 이 각도 넘게 꺾여야 65km/h 감속 (도). 기본은 CORNER_OBS_TURN
        self.GATE_CUT = 0.0             # lookahead 직선이 장애물 간격 안으로 이만큼까지 들어오는 것은 허용 (m)
        self.LINE_GRIP = 16.0           # 경로 곡률 코너 속도의 횡가속도 (m/s^2). CORNER_GRIP과 같은 값. 반경 40m 이상은 FAST_CORNER_GRIP 규칙 그대로
        self.LINE_CHORD = 3             # 곡률은 점 k-3, k, k+3 (30m 현)의 원으로 잰다. 기준 봇의 30m 평균 꺾임과 같은 눈금
        self.LINE_SPEED_FROM = 4        # 곡률을 보는 첫 점 (점 4 = 20m 앞 중심, 5~35m 현)
        self.WP_FIRST_DEFAULT = 5.0     # distance_to_way_points가 없을 때 첫 way-point 거리 가정 (m)

        # 상대 차량 (배틀 대비, 타임어택에는 영향 없음)
        self.OPP_RANGE = 40.0           # 이 거리 안의 앞차만 장애물로 취급 (m)
        self.OPP_HALF_WIDTH = 1.25

        # 사고 복구
        self.STUCK_SPEED = 3.0          # 이 속도 이하이면 멈춘 것으로 봄 (km/h)
        self.STUCK_TICKS = 15           # 멈춘 상태가 이만큼(0.1초 단위) 이어지면 후진 시작
        self.REVERSE_TICKS = 15         # 후진 유지 시간 (0.1초 단위)
        self.REVERSE_THROTTLE = -0.7
        self.WRONG_WAY_TICKS = 5        # moving_forward=False가 이만큼 이어지면 역주행으로 판단
        self.UTURN_SPEED = 25.0         # 역주행 복귀 중 속도 상한 (km/h)
        self.UTURN_THROTTLE = 0.5
        self.HEADING_MIN_SPEED = 8.0    # 이 속도 이상일 때만 차 방향 추정 갱신

        # ---------------- 상태 변수 ---------------- #
        self.has_started = False        # 한 번이라도 출발했는지 (출발 전 오작동 방지)
        self.stuck_count = 0
        self.reverse_count = 0
        self.reverse_steer = 0.0
        self.prev_target = 0.0
        self.commit_m = None            # 통과 방향을 정한 장애물의 to_middle
        self.commit_side = 0            # +1 오른쪽으로 통과, -1 왼쪽으로 통과
        self.last_steer = 0.0
        self.steer_hist = [0.0, 0.0]    # 아직 듣지 않은 조향 [2틱 전, 1틱 전]
        self.yaw_rate = 0.0             # 반응 모델의 회전 속도 (도/틱)
        self.gate_used = False          # 이번 틱에 장애물 통과 라인을 썼는지
        self.prev_moving_angle = None
        self.heading_est = 0.0          # 마지막으로 달리던 때의 도로 대비 차 방향 (도)
        self.wrong_way_count = 0
        self.tick = 0
        self.cur_speed = 0.0
        self.inside_obs = {}            # 바깥 통과로 정한 장애물 {to_middle: 코너 방향}
        self.plan = []                  # 차선 계획 [(구간 거리, 차선, 장애물 목록)]
        self.side_want = {}             # 시간 계산으로 고른 통과 방향 {to_middle: +1 / -1}
        self.plan_side = {}             # 계획에서 정한 장애물 통과 방향 {to_middle: +1 오른쪽 / -1 왼쪽}

        #
        # Editing area ends
        # ==========================================================#
        super().__init__()

    def control_driving(self, car_controls, sensing_info):

        # =========================================================== #
        # Area for writing code about driving rule ================= #
        # =========================================================== #
        # Editing area starts from here
        #

        self.tick += 1

        speed = _num(getattr(sensing_info, "speed", 0.0))
        to_middle = _num(getattr(sensing_info, "to_middle", 0.0))
        moving_angle = _num(getattr(sensing_info, "moving_angle", 0.0))
        collided = bool(getattr(sensing_info, "collided", False))
        angles = [_num(a) for a in (getattr(sensing_info, "track_forward_angles", None) or [])]
        obstacles = getattr(sensing_info, "track_forward_obstacles", None) or []
        opponents = getattr(sensing_info, "opponent_cars_info", None) or []

        half_limit = _num(getattr(self, "half_road_limit", 12.25), 12.25)
        if half_limit <= 3.0:
            half_limit = 12.25
        lane_limit = max(0.5, half_limit - self.EDGE_MARGIN)

        if speed > 10.0:
            self.has_started = True

        self.cur_speed = speed

        # 1) 목표 차선: 코너 라인 + 장애물/앞차 회피
        base_line = self.corner_line(angles, lane_limit)
        blockers = self.collect_blockers(obstacles, opponents, speed)
        target, blocked = self.choose_lane(blockers, to_middle, base_line, lane_limit, angles)
        if self.SIDE_TIME_ON and len(angles) >= 8 and not blocked:
            try:
                wps = getattr(sensing_info, "distance_to_way_points", None) or []
                if self.pick_sides(angles, wps, to_middle, moving_angle, lane_limit, speed):
                    target, blocked = self.choose_lane(blockers, to_middle, base_line, lane_limit, angles)
            except Exception:
                pass
        self.prev_target = target
        target = self.lead_target(target, speed)

        obs_all = []                    # 전방 200m 모든 장애물 (완만한 코너 grip 판단용)
        for obs in obstacles:
            try:
                d, m = float(obs["dist"]), float(obs["to_middle"])
            except (KeyError, TypeError, ValueError, IndexError):
                continue
            if d > -3.0 and _finite(d) and _finite(m):
                obs_all.append((d, m))

        # 장애물 없는 구간: 레이싱 라인으로 조향·속도 (LJA). 계산에 실패하면 아래 기존 방식
        line = None
        turn_limit = self.CORNER_OBS_TURN
        if (self.LINE_ON and not blockers and len(angles) >= 4
                and getattr(sensing_info, "moving_forward", True)
                and not any(d < self.LINE_CLEAR_DIST for d, m in obs_all)):
            try:
                wp_dists = getattr(sensing_info, "distance_to_way_points", None) or []
                line = self.plan_free_line(angles, wp_dists, to_middle, moving_angle, lane_limit)
            except Exception:
                line = None

        if line is not None:
            steering, target, _shift = self.steer_line(speed, moving_angle, angles, line, line, None)
            self.prev_target = target
            target_speed = self.line_speed(line, obs_all)
            # 장애물이 LINE_CLEAR_DIST 안에 들어오는 지점부터는 기존 방식이 맡으므로 그 뒤 코너는 기존 속도 계산을 상한으로
            # (LJA-b01: 라인 반경으로 빠르게 가다 전환 직후 중앙선 기준 감속이 늦어 64.8% 도로 이탈, 78.6% 장애물 충돌)
            ahead = [d for d, m in obs_all if d > 0.0]
            if ahead:
                switch_at = min(ahead) - self.LINE_CLEAR_DIST - self.LINE_SWITCH_PAD
                target_speed = min(target_speed, self.compute_target_speed(speed, angles, (), obs_all,
                                                                           from_dist=switch_at))
        else:
            # 2) 조향
            avoid_dist = None
            for d, m, hw in blockers:
                if d > 0.0 and abs(target - to_middle) > 0.5 and (avoid_dist is None or d < avoid_dist):
                    avoid_dist = d
            gate = None
            if self.GATE_ON and not blocked and len(angles) >= 8 and getattr(sensing_info, "moving_forward", True):
                try:
                    wp_dists = getattr(sensing_info, "distance_to_way_points", None) or []
                    gate = self.plan_gate_line(angles, wp_dists, to_middle, moving_angle, lane_limit)
                except Exception:
                    gate = None
            self.gate_used = gate is not None
            if gate is not None:
                # 옆으로 옮기는 각도 상한은 지금 차선을 그대로 따라가는 경로 기준으로 건다
                keep = self.pack_line(gate["X"], gate["Y"], gate["H"], gate["S"], np.full(len(gate["S"]), to_middle),
                                      gate["lo"], gate["hi"], to_middle, gate["theta0"])
                steering, target, _shift = self.steer_line(speed, moving_angle, angles, gate, keep, None,
                                                           look=self.gate_look(gate, speed), gain=self.GATE_GAIN)
            else:
                steering = self.compute_steering(speed, to_middle, moving_angle, angles, target, avoid_dist)

            # 3) 속도
            obs_near = [(d, m) for d, m, hw in blockers if 0.0 < d < self.HAIRPIN_OBS_DIST]
            obs_corner = obs_all
            if self.FAR_OBS_CORNER:
                obs_corner = [(d, m) for d, m in obs_all if not self.far_from_plan(d, m, angles, to_middle)]
            target_speed = self.compute_target_speed(speed, angles, obs_near, obs_corner)
            if gate is not None:
                target_speed = min(target_speed, self.line_speed(gate, obs_corner))
                turn_limit = self.GATE_OBS_TURN
        if blocked:
            target_speed = min(target_speed, self.OBS_SPEED_CAP)
        target_speed = min(target_speed, self.path_speed_cap(blockers, to_middle, speed))
        target_speed = min(target_speed, self.avoid_speed_cap(blockers, angles, to_middle, target, moving_angle,
                                                              turn_limit))
        throttle, brake = self.speed_control(speed, target_speed)

        # 4) 역주행 처리: 뒤로 돈 채 전진 중이면 크게 돌아 정방향으로
        #    (9차 주행: 복구 후 역주행으로 벽까지 가서 20초 손실)
        moving_forward = bool(getattr(sensing_info, "moving_forward", True))
        self.update_heading(speed, moving_angle, moving_forward)
        if not moving_forward and speed > self.STUCK_SPEED and self.reverse_count == 0:
            self.wrong_way_count += 1
        else:
            self.wrong_way_count = 0
        if self.wrong_way_count >= self.WRONG_WAY_TICKS:
            # 역주행 중 moving_angle 부호는 실제 방향과 반대 -> 같은 부호로 꺾으면 정방향 쪽으로 돈다
            steering = 1.0 if moving_angle >= 0 else -1.0
            throttle = self.UTURN_THROTTLE if speed < self.UTURN_SPEED else 0.0
            brake = 0.0 if speed < self.UTURN_SPEED else 0.4

        # 5) 멈춤/충돌 복구 (후진)
        steering, throttle, brake = self.recovery(speed, collided, steering, throttle, brake,
                                                  to_middle, moving_angle)

        self.last_steer = steering
        self.yaw_rate = self.next_rate(self.yaw_rate, self.steer_hist[0], speed)
        self.steer_hist = [self.steer_hist[1], _clamp(steering, -1.0, 1.0)]

        car_controls.steering = _clamp(steering, -1.0, 1.0)
        car_controls.throttle = _clamp(throttle, -1.0, 1.0)
        car_controls.brake = _clamp(brake, 0.0, 1.0)

        if self.is_debug and self.tick % 10 == 0:
            print("[KJH] spd {:.1f}/{:.1f} mid {:.2f}->{:.2f} ang {:.1f} | st {:.2f} th {:.2f} br {:.2f} obs {} rev {}"
                  .format(speed, target_speed, to_middle, target, moving_angle,
                          car_controls.steering, car_controls.throttle, car_controls.brake,
                          len(blockers), self.reverse_count))

        #
        # Editing area ends
        # ==========================================================#
        return car_controls

    # ------------------------------------------------------------------ #
    # custom 함수 (KJH ver)
    # ------------------------------------------------------------------ #
    def corner_line(self, angles, lane_limit):
        """다가오는 코너 안쪽으로 살짝 붙는 기본 주행 라인 (to_middle 기준 m)."""
        if len(angles) < 4:
            return 0.0
        near = angles[3] if len(angles) > 3 else angles[-1]   # 약 40m 앞
        offset = near * self.CORNER_LINE_GAIN                 # + 오른쪽 코너 -> 오른쪽(+)이 안쪽
        limit = min(self.CORNER_LINE_MAX, lane_limit)
        return _clamp(offset, -limit, limit)

    def collect_blockers(self, obstacles, opponents, speed):
        """회피해야 할 물체 목록 [(dist, to_middle, half_width)]."""
        speed_mps = max(0.0, speed) / 3.6
        obs_range = _clamp(speed_mps * self.OBS_RANGE_SEC, self.OBS_RANGE_MIN, self.OBS_RANGE_MAX)
        blockers = []
        for obs in obstacles:
            try:
                d = float(obs["dist"])
                m = float(obs["to_middle"])
            except (KeyError, TypeError, ValueError, IndexError):
                continue
            if -3.0 < d <= obs_range and _finite(d) and _finite(m):
                blockers.append((d, m, self.OBS_HALF_WIDTH))
        for car in opponents:
            try:
                d = float(car["dist"])
                m = float(car["to_middle"])
                s = float(car.get("speed", 0.0))
            except (KeyError, TypeError, ValueError, AttributeError):
                continue
            # 앞에 있고 나보다 느린 차만 장애물로 본다 (OT 상위팀 전략)
            if 0.0 < d <= self.OPP_RANGE and s < speed and _finite(d) and _finite(m):
                blockers.append((d, m, self.OPP_HALF_WIDTH))
        return blockers

    def choose_lane(self, blockers, to_middle, base_line, lane_limit, angles=()):
        """장애물을 거리순 '구간'으로 묶어 구간마다 지날 차선을 정하는 순차 계획 (DP).
        반환: (첫 구간의 목표 to_middle, 피할 곳이 없었는지).
        (claude-01 로그 34.1%: 14m 앞 장애물과 40m 앞 장애물을 한 차선으로 동시에 피하려다
         14m 앞 장애물 앞을 가로질러 충돌, 약 12초 손실 -> 구간별로 따로 피하도록 변경)"""
        self.plan = []
        if not blockers:
            self.plan_side = {}
            self.commit_m = None
            self.commit_side = 0
            self.inside_obs = {}
            return base_line, False

        clearance_extra = self.CAR_HALF_WIDTH + self.OBS_MARGIN

        # 거리순 구간 만들기
        stations = []
        for d, m, hw in sorted(blockers, key=lambda b: b[0]):
            if stations and d - stations[-1][0] < self.STATION_GAP:
                stations[-1][1].append((m, hw))
            else:
                stations.append([d, [(m, hw)]])
        stations = stations[:self.MAX_STATIONS]

        n = int(2 * lane_limit / self.LANE_STEP) + 1
        lanes = -lane_limit + self.LANE_STEP * np.arange(n)
        slope = math.tan(math.radians(min(self.PLAN_SHIFT_DEG, self.max_shift_deg(self.cur_speed))))
        shift = np.abs(lanes[None, :] - lanes[:, None])      # [이전 차선, 다음 차선]

        # 가장 가까운 장애물에 대해 한 번 정한 통과 방향을 유지 (8차 주행: 막판에 방향이 뒤집혀 충돌)
        first_d, first_obs = stations[0]
        nearest_m = min(first_obs, key=lambda o: abs(o[0] - to_middle))[0]
        committed_side = 0
        if (first_d < self.CROSS_DIST and self.commit_m is not None
                and abs(self.commit_m - nearest_m) < 0.6):
            committed_side = self.commit_side
            # 차가 이미 반대편으로 완전히 넘어가 있으면 고정을 푼다 (claude-13 12.7%: 흔들려 오른쪽으로
            # 넘어간 뒤에도 왼쪽 통과를 고집해 10m 앞 장애물 앞을 가로질러 충돌)
            if (to_middle - nearest_m) * committed_side < -(self.OBS_HALF_WIDTH + clearance_extra):
                committed_side = 0

        seen = set(round(m, 1) for d, m, hw in blockers)
        self.inside_obs = dict((k, v) for k, v in self.inside_obs.items() if k in seen)

        def turn_before(d):
            """장애물 직전 INSIDE_TURN_SPAN m 동안 도로가 꺾인 각도 (+ 오른쪽)."""
            if not angles:
                return 0.0
            i1 = int(_clamp(d / 10.0, 0, len(angles) - 1))
            i0 = int(i1 - self.INSIDE_TURN_SPAN / 10.0)
            a0 = angles[i0] if i0 >= 0 else 0.0
            return _angle_diff(angles[i1], a0)

        def lane_cost(obs_list, d):
            """구간에서 차선별 비용과 막힘 여부. 장애물과 겹치면 큰 비용."""
            cost = self.LANE_BASE_COST * np.abs(lanes - base_line)
            hit = np.zeros(n, dtype=bool)
            turn = turn_before(d)
            for m, hw in obs_list:
                if 0.0 < d < self.SIDE_KEEP_DIST and abs(to_middle - m) > 0.3:
                    cost = cost + np.where((lanes - m) * (to_middle - m) < 0, self.SIDE_KEEP_COST, 0.0)
                want_side = self.side_want.get(round(m, 1), 0.0)
                if want_side != 0.0:
                    cost = cost + np.where((lanes - m) * want_side < 0, self.SIDE_TIME_COST, 0.0)
                plan_side = self.plan_side.get(round(m, 1), 0.0)
                if plan_side != 0.0 and 0.0 < d < self.PLAN_FLIP_DIST:
                    cost = cost + np.where((lanes - m) * plan_side < 0, self.PLAN_FLIP_COST, 0.0)
                # 급코너 직후 장애물은 바깥쪽으로 통과: 안쪽으로 지나가면 출구에서 차가 바깥으로 밀려
                # 장애물에 닿음 (claude-46/49: 23.6·64.9·68.3% 세 번 모두 안쪽 통과 중 충돌)
                # 한 번 판정한 장애물은 지나갈 때까지 유지 (코너에 들어서면 남은 꺾임이 줄어 판정이 풀려
                #  장애물 바로 앞에서 안쪽으로 뒤집히는 것 방지). 40도로는 94.8%의 42도 코너까지 걸려
                #  안쪽에 있던 차가 장애물 앞을 6m 가로지르다 충돌(claude-50) -> 50도
                key = round(m, 1)
                if abs(turn) >= self.INSIDE_TURN_DEG:
                    self.inside_obs[key] = 1.0 if turn > 0 else -1.0
                side = self.inside_obs.get(key, 0.0)
                extra = 0.0
                if side != 0.0:
                    cost = cost + np.where((lanes - m) * side > 0, self.INSIDE_PASS_COST, 0.0)
                    extra = self.EXIT_OBS_MARGIN
                gap = np.abs(lanes - m) - (hw + clearance_extra + extra)
                over = gap < 0.0
                hit |= over
                cost = cost + np.where(over, self.BLOCK_COST - self.BLOCK_COST_PER_M * gap, 0.0)
                cost = cost + np.where((~over) & (gap < self.TIGHT_GAP),
                                       self.TIGHT_GAP_COST * (self.TIGHT_GAP - gap), 0.0)
            return cost, hit

        def shift_cost(sh, dd):
            allowed = max(dd, 0.0) * slope
            return self.LANE_MOVE_COST * sh + self.SHIFT_OVER_COST * np.maximum(sh - allowed, 0.0)

        # 첫 구간: 현재 위치에서 출발
        d_eff = max(first_d, 0.0) + self.PLAN_FIRST_SLACK
        costs, hits = lane_cost(first_obs, first_d)
        costs = (costs + shift_cost(np.abs(lanes - to_middle), d_eff)
                 + self.LANE_HOLD_COST * np.abs(lanes - self.prev_target))
        if committed_side != 0:
            costs = costs + np.where((lanes - nearest_m) * committed_side < 0, self.COMMIT_COST, 0.0)
        back = []
        prev_d = first_d
        for d, obs_list in stations[1:]:
            total = costs[:, None] + shift_cost(shift, d - max(prev_d, 0.0))
            arg = np.argmin(total, axis=0)
            lc, lh = lane_cost(obs_list, d)
            costs = total[arg, np.arange(n)] + lc
            hits = hits[arg] | lh
            back.append(arg)
            prev_d = d

        # 끝 구간에서 최선 -> 첫 구간 차선으로 역추적
        j = int(np.argmin(costs))
        blocked = bool(hits[j])
        path = [float(lanes[j])]
        for arg in reversed(back):
            j = int(arg[j])
            path.insert(0, float(lanes[j]))
        best = float(lanes[j])
        self.plan = [(stations[k][0], path[k], stations[k][1]) for k in range(len(path))]
        sides = {}
        for k in range(len(path)):
            if 0.0 < stations[k][0] < self.PLAN_FLIP_DIST:
                for m, hw in stations[k][1]:
                    sides[round(m, 1)] = 1.0 if path[k] > m else -1.0
        self.plan_side = sides

        if first_d < self.CROSS_DIST:
            self.commit_m = nearest_m
            self.commit_side = 1 if best > nearest_m else -1
        else:
            self.commit_m = None
            self.commit_side = 0
        return best, blocked

    def lead_target(self, target, speed):
        """첫 구간이 lookahead 안에 있으면 계획 경로(첫 구간 -> 다음 구간)를 lookahead 지점에서 보간한 차선.
        다음 구간으로 옮기는 방향이 첫 구간 장애물에서 멀어지는 쪽일 때만 (지그재그에서 첫 장애물 쪽으로 깎지 않게)."""
        plan = getattr(self, "plan", None) or []
        if len(plan) < 2:
            return target
        d1, l1, obs1 = plan[0]
        d2, l2, _ = plan[1]
        look = _clamp(max(0.0, speed) / 3.6 * self.PP_LOOK_SEC, self.PP_LOOK_MIN, self.PP_LOOK_MAX)
        if d1 >= look or d2 <= d1:
            return target
        step = l2 - l1
        for m, hw in obs1:
            if (l1 - m) * step < 0.0:
                return target
        frac = _clamp((look - max(d1, 0.0)) / (d2 - max(d1, 0.0)), 0.0, self.LEAD_MAX_FRAC)
        return target + step * frac

    def far_from_plan(self, d, m, angles, to_middle):
        """장애물이 계획 차선(과 지금 차 위치에서 그 차선으로 가는 길)에서 충분히 먼지 (LJA).
        계획에 없는 먼 장애물은 어디로 지날지 모르므로 멀지 않은 것으로 본다."""
        lane = None
        for sd, sl, obs in (getattr(self, "plan", None) or []):
            if any(abs(om - m) < 0.05 for om, hw in obs) and abs(sd - d) <= self.STATION_GAP:
                lane = sl
                break
        if lane is None or not angles:
            return False
        turn = _angle_diff(angles[int(_clamp(d / 10.0, 0, len(angles) - 1))], 0.0)
        for pos in (lane, to_middle):
            gap = m - pos
            outside = gap * turn < 0.0
            if abs(gap) < (self.FAR_OBS_OUTSIDE if outside else self.FAR_OBS_INSIDE):
                return False
        # 차와 계획 차선이 장애물의 서로 다른 쪽이면 앞을 가로질러야 하므로 제외
        return (m - lane) * (m - to_middle) > 0.0

    def max_shift_deg(self, speed):
        """옆으로 옮길 때 도로 대비 진행 각도 상한 (도). 횡속도가 LAT_SPEED_MAX를 넘지 않게."""
        v = max(1.0, speed / 3.6)
        return math.degrees(math.asin(min(1.0, self.LAT_SPEED_MAX / v)))

    def path_speed_cap(self, blockers, to_middle, speed):
        """지금 진로(현재 to_middle)에 걸친 장애물이 가까우면 거리에 비례해 속도 상한.
        남은 거리 안에 옆으로 비킬 수 있으면 감속하지 않는다
        (시작점 로그: 이 상한이 브레이크 틱의 절반을 차지. 이미 비키는 중인데도 감속)."""
        cap = self.MAX_SPEED
        clearance_extra = self.CAR_HALF_WIDTH + self.PATH_BRAKE_MARGIN
        speed_mps = max(0.0, speed) / 3.6
        sin_avoid = math.sin(math.radians(min(self.PATH_AVOID_DEG, self.max_shift_deg(speed))))
        sin_max = math.sin(math.radians(self.PATH_AVOID_DEG))
        for d, m, hw in blockers:
            overlap = hw + clearance_extra - abs(to_middle - m)   # 더 비켜야 하는 거리 (m)
            if 0.0 < d < self.PATH_SLOW_DIST and overlap > self.PATH_GRAZE:
                need = overlap / sin_avoid + speed_mps * self.PATH_REACT_SEC
                if d < need:
                    # 남은 거리 안에 비킬 수 있는 가장 빠른 속도까지만 감속
                    # (claude-pc-01-v2 33.4%: 헤어핀 출구에서 이미 비키는 중인데 25+1.5x거리 공식으로
                    #  74 -> 24km/h까지 brake 1.0, 약 2초 손실)
                    # 고속: sin = LAT_SPEED_MAX / v  ->  d = overlap x v / LAT + v x REACT
                    v_ok = d / (overlap / self.LAT_SPEED_MAX + self.PATH_REACT_SEC)
                    if v_ok * sin_max < self.LAT_SPEED_MAX:
                        # 저속: 각도 상한 PATH_AVOID_DEG  ->  d = overlap / sin_max + v x REACT
                        v_ok = max(0.0, d - overlap / sin_max) / self.PATH_REACT_SEC
                    cap = min(cap, max(self.PATH_SLOW_BASE, v_ok * 3.6))
        return cap

    def avoid_speed_cap(self, blockers, angles, to_middle, target, moving_angle, turn_limit=20.0):
        """회피가 어려운 상황에서 미리 감속.
        - 장애물 바로 앞에 큰 코너가 있으면 (9차: 코너 출구 장애물에 반복 충돌)
        - 옆으로 크게 비켜야 하면 (9차: 90km/h 이상에서 크게 비키다 가장자리 이탈)"""
        cap = self.MAX_SPEED
        near = [b for b in blockers if 0.0 < b[0] < self.CORNER_OBS_DIST]
        if not near:
            return cap
        # 장애물마다 그 지점까지 도로가 크게 꺾이면, 그 지점에서 CORNER_OBS_SPEED가 되도록 감속 계획
        # (claude-11 60.7%: 가장 가까운 장애물(직선, 13m)만 보고 47m 앞 코너 안 장애물을 놓쳐
        #  153km/h로 진입, 바깥으로 밀려 충돌)
        v_obs = self.CORNER_OBS_SPEED / 3.6
        for d, m, hw in near:
            upto = min(len(angles) - 1, int(d / 10.0) + 1)
            if upto < 1:
                continue
            turn = max(abs(_angle_diff(angles[i], angles[0])) for i in range(upto + 1))
            if turn > turn_limit and not (
                    self.FAR_OBS_AVOID and self.far_from_plan(d, m, angles, to_middle)):
                allowed = math.sqrt(v_obs * v_obs + 2.0 * self.CORNER_OBS_DECEL * max(0.0, d - self.CORNER_OBS_BUFFER))
                cap = min(cap, allowed * 3.6)
        near_turn = max([abs(a) for a in angles[:5]] or [0.0])
        if abs(target - to_middle) > self.BIG_SHIFT and near_turn >= self.BIG_SHIFT_TURN_DEG:
            cap = min(cap, self.BIG_SHIFT_SPEED)
        if self.OUT_LANE_ON:
            cap = min(cap, self.outside_lane_cap(angles))
        return cap

    def outside_lane_cap(self, angles):
        """급코너 뒤 계획 차선이 코너 바깥쪽이면, 코너 시작에서 OUT_LANE_SPEED가 되는 속도 상한 (LJA)."""
        cap = self.MAX_SPEED
        pts = [0.0] + list(angles)
        v_in = self.OUT_LANE_SPEED / 3.6
        for i in range(min(len(pts) - 2, 9)):
            turn = _angle_diff(pts[i + 2], pts[i])
            if abs(turn) < self.OUT_LANE_TURN:
                continue
            sign = 1.0 if turn > 0 else -1.0
            start = 10.0 * i
            for d, lane, obs in self.plan:
                if start <= d <= start + self.OUT_LANE_DIST:
                    if -lane * sign >= self.OUT_LANE_MIN:
                        cap = min(cap, 3.6 * math.sqrt(v_in * v_in + 2.0 * self.BRAKE_DECEL * max(0.0, start - 10.0)))
                    break
        return cap

    def compute_steering(self, speed, to_middle, moving_angle, angles, target, avoid_dist):
        """Pure pursuit: 전방 도로 모양으로 목표 차선 위 L m 앞 점을 만들고, 그 점을 지나는 곡률로 조향.
        (claude-02 로그 61%·68%·96.6%: 예전 방식은 20~30m 앞 도로 각도를 그대로 따라가
         코너 안쪽을 깎다가 안쪽 장애물·벽에 충돌 -> 목표 차선을 기하적으로 따라가게 변경)"""
        speed_mps = max(0.0, speed) / 3.6
        look = _clamp(speed_mps * self.PP_LOOK_SEC, self.PP_LOOK_MIN, self.PP_LOOK_MAX)
        max_lateral = self.MAX_LATERAL_DEG
        shift_cap = self.max_shift_deg(speed)
        if avoid_dist is not None:
            look_min = max(self.AVOID_LOOKAHEAD_MIN, speed_mps * self.AVOID_LOOK_MIN_SEC)
            look = _clamp(avoid_dist * self.AVOID_LOOKAHEAD_RATIO, look_min, look)
            max_lateral = _clamp(self.AVOID_MAX_LATERAL_DEG - (speed - 60.0) * self.AVOID_LATERAL_DROP,
                                 self.MAX_LATERAL_DEG * 0.8, self.AVOID_MAX_LATERAL_DEG)

        dx, dy0, head = self.predict_pose(speed, moving_angle)
        sx, sy = dx, to_middle + dy0                    # 조향이 들을 때의 차 위치
        tx, ty, th = _path_point(angles, look + math.hypot(dx, dy0))
        nx, ny = -math.sin(th), math.cos(th)            # 오른쪽 법선
        # 지금 차선 그대로 가는 점(도로 따라가기)과 목표 차선 점의 방향 차이 = 옆으로 옮기는 각도
        keep = math.atan2(ty + ny * to_middle - sy, tx + nx * to_middle - sx)
        px = tx + nx * target - sx
        py = ty + ny * target
        dy = py - sy
        want = math.atan2(dy, px)
        # 옆으로 옮기는 각도는 예전 조향과 같은 상한 (claude-04: 상한이 없어 140km/h에서 24도로 꺾여 반대편 벽까지)
        cap = math.radians(min(max_lateral, shift_cap))
        want = keep + _clamp(want - keep, -cap, cap)
        alpha = want - math.radians(head)
        dist = math.hypot(px, dy)
        curvature = 2.0 * math.sin(alpha) / max(dist, 1.0)
        steering = curvature * (self.PP_S0 + self.PP_SV * speed)

        # 감쇠: 진행 각도가 빠르게 변하는 중이면 그만큼 덜 꺾는다
        if speed > 20.0 and self.prev_moving_angle is not None:
            rate = _clamp(moving_angle - self.prev_moving_angle, -15.0, 15.0)
            # 고속일수록 감쇠를 키운다 (claude-40: 170km/h에서 +-7m 진동 후 벽 충돌)
            #  직선에서만 키움: 코너에서도 키우면 진입이 둔해져 claude-42에서 코너 구간 3초 손해
            damp = self.PP_DAMP
            if angles and max(abs(x) for x in angles[:6]) < self.PP_DAMP_STRAIGHT_DEG:
                damp *= max(1.0, speed / self.PP_DAMP_REF_SPEED) ** 2
            if self.LAG_ON and speed > self.LAG_V1:
                damp *= self.LAG_DAMP
            steering -= damp * rate
        self.prev_moving_angle = moving_angle
        return steering

    # ------------------------------------------------------------------ #
    # 레이싱 라인 (LJA, 1221_203sec/my_car.py에서 가져옴). 장애물이 없는 구간에서만 쓴다
    # ------------------------------------------------------------------ #
    def next_rate(self, rate, steer, speed):
        """반응 모델 한 틱: 회전 속도(도/틱)."""
        mps = max(speed, 10.0) / 3.6
        top = math.degrees(self.LAG_ACC / mps * self.LAG_DT)
        want = _clamp(steer * _interp(speed, self.LAG_V, self.LAG_RATE), -top, top)
        rho = _interp(speed, self.LAG_V, self.LAG_RHO)
        return rho * rate + (1.0 - rho) * want

    def predict_pose(self, speed, moving_angle):
        """LAG_TICKS 뒤 차의 (앞으로 간 거리, 옆으로 간 거리, 진행 각도). 지금 도로 방향이 x축."""
        w = _clamp((speed - self.LAG_V0) / max(1.0, self.LAG_V1 - self.LAG_V0), 0.0, 1.0)
        if not self.LAG_ON or w <= 0.0:
            return 0.0, 0.0, moving_angle
        step = speed / 3.6 * self.LAG_DT * w
        x = y = 0.0
        ang, rate = moving_angle, self.yaw_rate
        for k in range(int(self.LAG_TICKS)):
            rate = self.next_rate(rate, self.steer_hist[min(k, 1)], speed)
            x += step * math.cos(math.radians(ang + 0.5 * rate * w))
            y += step * math.sin(math.radians(ang + 0.5 * rate * w))
            ang += rate * w
        return x, y, ang

    def damp_steer(self, steering, speed, moving_angle, angles):
        """감쇠: 진행 각도가 빠르게 변하는 중이면 그만큼 덜 꺾는다."""
        if speed > 20.0 and self.prev_moving_angle is not None:
            rate = _clamp(moving_angle - self.prev_moving_angle, -15.0, 15.0)
            # 고속일수록 감쇠를 키운다 (claude-40: 170km/h에서 +-7m 진동 후 벽 충돌)
            #  직선에서만 키움: 코너에서도 키우면 진입이 둔해져 claude-42에서 코너 구간 3초 손해
            damp = self.PP_DAMP
            if angles and max(abs(x) for x in angles[:6]) < self.PP_DAMP_STRAIGHT_DEG:
                damp *= max(1.0, speed / self.PP_DAMP_REF_SPEED) ** 2
            if self.LAG_ON and speed > self.LAG_V1:
                damp *= self.LAG_DAMP
            steering -= damp * rate
        self.prev_moving_angle = moving_angle
        return steering

    # ------------------------------------------------------------------ #
    # 레이싱 라인 (LJA)
    # ------------------------------------------------------------------ #
    def centerline(self, angles, wp_dists):
        """도로 좌표계(x: 지금 도로 방향, y: 오른쪽, 차의 종방향 위치가 원점)의 중앙선을 LINE_DS 간격으로.
        중앙선은 꺾은선: 첫 way-point까지 방향 0, 그다음 way-point i -> i+1 (10m)은 방향 angles[i].
        (LJA-base-1 로그로 확인: way-point를 지나면 새 angles = 이전 angles[1:] - 이전 angles[0])
        반환: X, Y, 법선 방향 H(rad, 구간 중점 사이 보간), 중앙선 거리 S"""
        d0 = self.WP_FIRST_DEFAULT
        if wp_dists:
            first = _num(wp_dists[0], -1.0)
            if 0.0 <= first <= 12.0:
                d0 = first
        heads = [0.0]
        for a in angles:
            step = _angle_diff(a, heads[-1])
            if abs(step) > 100.0:          # 결승선 근처 이상값 (LJA-base-1 99.5%: [7, 12, 15, -152, 58])
                step = 0.0
            heads.append(heads[-1] + step)
        lens = np.array([max(d0, 0.5)] + [10.0] * len(angles))
        hr = np.radians(np.array(heads))
        seg_start = np.concatenate([[0.0], np.cumsum(lens)])
        vx = np.concatenate([[0.0], np.cumsum(lens * np.cos(hr))])
        vy = np.concatenate([[0.0], np.cumsum(lens * np.sin(hr))])
        S = np.arange(0.0, seg_start[-1] + 1e-6, self.LINE_DS)
        seg = np.minimum(np.searchsorted(seg_start, S, side="right") - 1, len(lens) - 1)
        u = S - seg_start[seg]
        X = vx[seg] + u * np.cos(hr[seg])
        Y = vy[seg] + u * np.sin(hr[seg])
        H = np.interp(S, seg_start[:-1] + 0.5 * lens, hr)
        return X, Y, H, S

    def line_qp(self, X, Y, H, n0, theta0, lo, hi, reg=None):
        """경로 점마다 중앙선에서의 옆 거리 n: 이웃 점 2차 차분(≈곡률) 제곱합 최소, lo <= n <= hi, n[0] = 차 위치.
        시작 방향은 차 진행 방향(theta0)에 맞춘다. 점 40개 남짓이라 active set으로 바로 푼다."""
        K = len(X)
        Nx = -np.sin(H)
        Ny = np.cos(H)
        m = K - 2
        A = np.zeros((2 * m + 2, K))
        b = np.zeros(2 * m + 2)
        r = np.arange(m)
        i = r + 1
        A[r, i - 1] = Nx[i - 1]
        A[r, i] = -2.0 * Nx[i]
        A[r, i + 1] = Nx[i + 1]
        b[r] = X[i - 1] - 2.0 * X[i] + X[i + 1]
        A[m + r, i - 1] = Ny[i - 1]
        A[m + r, i] = -2.0 * Ny[i]
        A[m + r, i + 1] = Ny[i + 1]
        b[m + r] = Y[i - 1] - 2.0 * Y[i] + Y[i + 1]
        w = self.LINE_HEAD_W
        step = math.hypot(X[1] - X[0], Y[1] - Y[0])
        A[2 * m, 0] = -w * Nx[0]
        A[2 * m, 1] = w * Nx[1]
        b[2 * m] = w * (X[1] - X[0] - step * math.cos(theta0))
        A[2 * m + 1, 0] = -w * Ny[0]
        A[2 * m + 1, 1] = w * Ny[1]
        b[2 * m + 1] = w * (Y[1] - Y[0] - step * math.sin(theta0))
        Hm = A.T.dot(A) + (self.LINE_REG if reg is None else reg) * np.eye(K)
        g = A.T.dot(b)

        lo = lo.copy()
        hi = hi.copy()
        lo[0] = hi[0] = n0
        bad = lo > hi
        if bad.any():
            mid = 0.5 * (lo[bad] + hi[bad])
            lo[bad] = mid
            hi[bad] = mid
        state = np.zeros(K, dtype=int)         # 0 자유, -1 아래 경계, 1 위 경계, 2 고정
        state[hi - lo < 1e-6] = 2
        n = np.clip(np.zeros(K), lo, hi)
        for _ in range(self.LINE_QP_ITERS):
            n[state == -1] = lo[state == -1]
            n[state == 1] = hi[state == 1]
            n[state == 2] = lo[state == 2]
            free = state == 0
            if free.any():
                fix = ~free
                rhs = -(g[free] + Hm[np.ix_(free, fix)].dot(n[fix]))
                nf = np.linalg.solve(Hm[np.ix_(free, free)], rhs)
                fi = np.nonzero(free)[0]
                vlo = nf < lo[free] - 1e-6
                vhi = nf > hi[free] + 1e-6
                if vlo.any() or vhi.any():
                    state[fi[vlo]] = -1
                    state[fi[vhi]] = 1
                    continue
                n[free] = nf
            grad = Hm.dot(n) + g
            rel = ((state == -1) & (grad < -1e-6)) | ((state == 1) & (grad > 1e-6))
            if not rel.any():
                break
            state[rel] = 0
        return np.clip(n, lo, hi)

    def plan_free_line(self, angles, wp_dists, to_middle, moving_angle, lane_limit):
        """장애물을 빼고 도로 폭만 제약으로 둔 레이싱 라인."""
        X, Y, H, S = self.centerline(angles, wp_dists)
        width = max(0.5, lane_limit - self.LINE_EDGE)
        lo = np.full(len(S), -width)
        hi = np.full(len(S), width)
        theta0 = math.radians(_clamp(moving_angle, -60.0, 60.0))
        n = self.line_qp(X, Y, H, to_middle, theta0, lo, hi)
        return self.pack_line(X, Y, H, S, n, lo, hi, to_middle, theta0)

    def plan_gate_line(self, angles, wp_dists, to_middle, moving_angle, lane_limit):
        """self.plan(차선 계획)의 통과 방향을 제약으로 넣은 곡률 최소 경로. 직선이 아니거나 계획이 없으면 None."""
        if not self.plan:
            return None
        upto = int(_clamp((max(self.plan[0][0], 0.0) + self.GATE_STRAIGHT_PAST) / 10.0 + 1, 3, 8))
        if max(abs(a) for a in angles[:upto]) > self.GATE_STRAIGHT_DEG:
            return None
        X, Y, H, S = self.centerline(angles, wp_dists)
        lo = np.full(len(S), -lane_limit)
        hi = np.full(len(S), lane_limit)
        for d, lane, obs_list in self.plan:
            near = (S >= d - self.GATE_PRE) & (S <= d + self.GATE_POST)
            for m, hw in obs_list:
                need = hw + self.CAR_HALF_WIDTH + self.GATE_MARGIN
                if lane > m:
                    lo[near] = np.maximum(lo[near], m + need)
                else:
                    hi[near] = np.minimum(hi[near], m - need)
        theta0 = math.radians(_clamp(moving_angle, -60.0, 60.0))
        n = self.line_qp(X, Y, H, to_middle, theta0, lo, hi, reg=self.GATE_REG)
        return self.pack_line(X, Y, H, S, n, lo, hi, to_middle, theta0)

    def pick_sides(self, angles, wp_dists, to_middle, moving_angle, lane_limit, speed):
        """장애물 좌/우 조합별 통과 시간을 비교해 self.side_want를 정한다. 새로 정했으면 True."""
        seen = set(round(m, 1) for d, lane, obs in self.plan for m, hw in obs)
        self.side_want = dict((k, v) for k, v in self.side_want.items() if k in seen)
        near = [st for st in self.plan if -2.0 < st[0] < self.SIDE_TIME_MAX][:int(self.SIDE_TIME_N)]
        free = [i for i, st in enumerate(near) if st[0] >= self.SIDE_TIME_MIN
                and not any(round(m, 1) in self.side_want for m, hw in st[2])]
        pts = [0.0] + list(angles)
        sharp = [10.0 * i for i in range(len(pts) - 2)
                 if abs(_angle_diff(pts[i + 2], pts[i])) >= self.SIDE_TIME_TURN]
        if sharp:
            free = [i for i in free if near[i][0] + 20.0 < sharp[0]]
        if not free:
            return False
        X, Y, H, S = self.centerline(angles, wp_dists)
        theta0 = math.radians(_clamp(moving_angle, -60.0, 60.0))
        now = [[1 if lane > m else -1 for m, hw in obs] for d, lane, obs in near]

        def line_time(sides):
            lo = np.full(len(S), -lane_limit)
            hi = np.full(len(S), lane_limit)
            for (d, lane, obs), side in zip(near, sides):
                w = (S >= d - self.GATE_POST) & (S <= d + self.GATE_POST)
                for (m, hw), sd in zip(obs, side):
                    need = hw + self.CAR_HALF_WIDTH + self.GATE_MARGIN
                    if sd > 0:
                        lo[w] = np.maximum(lo[w], m + need)
                    else:
                        hi[w] = np.minimum(hi[w], m - need)
            if (lo > hi).any():
                return None
            n = self.line_qp(X, Y, H, to_middle, theta0, lo, hi, reg=self.GATE_REG)
            far = S > 15.0
            if (n[far] < lo[far] - 0.3).any() or (n[far] > hi[far] + 0.3).any():
                return None
            q = self.pack_line(X, Y, H, S, n, lo, hi, to_middle, theta0)
            x, y, L = q["Qx"], q["Qy"], q["L"]
            K = len(x)
            v = np.full(K, self.MAX_SPEED / 3.6)
            i = np.arange(2, K - 2)
            ax, ay = x[i] - x[i - 2], y[i] - y[i - 2]
            bx, by = x[i + 2] - x[i], y[i + 2] - y[i]
            cx, cy = x[i + 2] - x[i - 2], y[i + 2] - y[i - 2]
            kap = 2.0 * np.abs(ax * by - ay * bx) / (np.hypot(ax, ay) * np.hypot(bx, by) * np.hypot(cx, cy) + 1e-6)
            v[i] = np.minimum(v[i], np.sqrt(self.SIDE_TIME_GRIP / np.maximum(kap, 1e-5)))
            ds = np.diff(L)
            for j in range(K - 2, -1, -1):
                v[j] = min(v[j], math.sqrt(v[j + 1] ** 2 + 2.0 * self.BRAKE_DECEL * ds[j]))
            v[0] = min(v[0], max(speed / 3.6, 5.0))
            for j in range(1, K):
                v[j] = min(v[j], math.sqrt(v[j - 1] ** 2 + 2.0 * 3.0 * ds[j - 1]))
            return float((2.0 * ds / (v[1:] + v[:-1])).sum()) - self.SIDE_TIME_END * float(v[-3])

        base = line_time(now)
        best, pick = None, None
        for bits in range(1, 2 ** len(free)):
            sides = [list(x) for x in now]
            for b, i in enumerate(free):
                if bits >> b & 1:
                    go = -sides[i][0]
                    sides[i] = [go] * len(sides[i])
            t = line_time(sides)
            if t is not None and (best is None or t < best):
                best, pick = t, sides
        if pick is None or (base is not None and best > base - self.SIDE_TIME_GAIN):
            return False
        for i in free:
            if pick[i] != now[i]:
                for (m, hw), sd in zip(near[i][2], pick[i]):
                    self.side_want[round(m, 1)] = float(sd)
        return True

    def gate_look(self, line, speed):
        """차에서 lookahead 점까지 직선으로 가도 장애물 간격을 침범하지 않는 가장 먼 lookahead (m)."""
        look = _clamp(max(0.0, speed) / 3.6 * self.PP_LOOK_SEC, self.PP_LOOK_MIN, self.PP_LOOK_MAX)
        low = max(self.AVOID_LOOKAHEAD_MIN, max(0.0, speed) / 3.6 * self.AVOID_LOOK_MIN_SEC)
        S, n = line["S"], line["n"]
        while look > low:
            i = np.nonzero((S > 0.0) & (S < look))[0]
            if len(i) == 0:
                break
            # 직선(차 -> lookahead 점)이 각 지점의 도로 법선과 만나는 옆 거리
            qx, qy = line["Qx"], line["Qy"]
            ex = np.interp(look, S, qx) - qx[0]
            ey = np.interp(look, S, qy) - qy[0]
            c_h, s_h = np.cos(line["H"][i]), np.sin(line["H"][i])
            den = ex * c_h + ey * s_h
            if (den < 1e-3).any():
                look -= 2.5
                continue
            rx, ry = line["X"][i] - qx[0], line["Y"][i] - qy[0]
            chord = (rx * ey - ry * ex) / den
            if (chord >= np.minimum(line["lo"][i], n[i]) - self.GATE_CUT).all() and (
                    chord <= np.maximum(line["hi"][i], n[i]) + self.GATE_CUT).all():
                break
            look -= 2.5
        return max(look, low)

    def pack_line(self, X, Y, H, S, n, lo, hi, n0, theta0):
        Qx = X - np.sin(H) * n
        Qy = Y + np.cos(H) * n
        L = np.concatenate([[0.0], np.cumsum(np.hypot(np.diff(Qx), np.diff(Qy)))])
        return {"X": X, "Y": Y, "H": H, "S": S, "n": n, "lo": lo, "hi": hi, "n0": n0, "theta0": theta0,
                "Qx": Qx, "Qy": Qy, "L": L}

    def steer_line(self, speed, moving_angle, angles, line, free, avoid_dist, look=None, gain=0.0):
        """경로 위 lookahead 점으로 pure pursuit. 반환: (steering, 그 점의 옆 거리, 장애물 때문에 라인에서 벗어난 거리).
        옆으로 옮기는 각도 상한(asin(6/속도))은 장애물 때문에 라인에서 벗어나는 만큼에만 건다
        (라인 자체는 곡률 최소라 부드럽다. claude-04: 상한 없이 비키면 140km/h에서 24도로 꺾여 벽까지)."""
        speed_mps = max(0.0, speed) / 3.6
        if look is None:
            look = _clamp(speed_mps * self.PP_LOOK_SEC, self.PP_LOOK_MIN, self.PP_LOOK_MAX)
        max_lateral = self.MAX_LATERAL_DEG
        if avoid_dist is not None:
            look_min = max(self.AVOID_LOOKAHEAD_MIN, speed_mps * self.AVOID_LOOK_MIN_SEC)
            look = _clamp(avoid_dist * self.AVOID_LOOKAHEAD_RATIO, look_min, look)
            max_lateral = _clamp(self.AVOID_MAX_LATERAL_DEG - (speed - 60.0) * self.AVOID_LATERAL_DROP,
                                 self.MAX_LATERAL_DEG * 0.8, self.AVOID_MAX_LATERAL_DEG)
        dx, dy0, head = self.predict_pose(speed, moving_angle)
        x0 = float(line["Qx"][0]) + dx
        y0 = float(line["Qy"][0]) + dy0
        look += math.hypot(dx, dy0)
        px = _interp(look, line["L"], line["Qx"])
        py = _interp(look, line["L"], line["Qy"])
        fx = _interp(look, free["L"], free["Qx"])
        fy = _interp(look, free["L"], free["Qy"])
        want = math.atan2(py - y0, px - x0)
        base = math.atan2(fy - y0, fx - x0)
        cap = math.radians(min(max_lateral, self.max_shift_deg(speed)))
        want = base + _clamp(want - base, -cap, cap)
        alpha = want - math.radians(head)
        dist = math.hypot(px - x0, py - y0)
        curvature = 2.0 * math.sin(alpha) / max(dist, 1.0)
        scale = self.PP_S0 + self.PP_SV * speed
        if gain > 0.0:
            real = 1.0 / float(np.interp(speed, self.GATE_KAPPA_V, self.GATE_KAPPA))
            scale += gain * max(0.0, real - scale)
        steering = curvature * scale
        steering = self.damp_steer(steering, speed, moving_angle, angles)
        target = _interp(look, line["L"], line["n"])
        shift = abs(target - _interp(look, free["L"], free["n"]))
        return steering, target, shift

    def line_speed(self, line, obs_all=()):
        """경로 곡률(LINE_CHORD 점 양쪽 3점 원)과 감속 거리로 지금 낼 수 있는 최대 속도(km/h).
        그립·감속도는 compute_target_speed와 같은 규칙: 반경 FAST_CORNER_RADIUS 이상이고 근처에 장애물이 없으면
        FAST_CORNER_GRIP, 아니면 LINE_GRIP. 근처에 장애물이 없으면 CLEAR_BRAKE_DECEL, 아니면 BRAKE_DECEL."""
        Qx = line["Qx"]
        Qy = line["Qy"]
        L = line["L"]
        K = len(Qx)
        c = int(self.LINE_CHORD)
        k = np.arange(max(c, self.LINE_SPEED_FROM), K - c)
        if len(k) == 0:
            return self.MAX_SPEED
        ax = Qx[k] - Qx[k - c]
        ay = Qy[k] - Qy[k - c]
        bx = Qx[k + c] - Qx[k]
        by = Qy[k + c] - Qy[k]
        cx = Qx[k + c] - Qx[k - c]
        cy = Qy[k + c] - Qy[k - c]
        cross = np.abs(ax * by - ay * bx)
        den = np.hypot(ax, ay) * np.hypot(bx, by) * np.hypot(cx, cy) + 1e-6
        kap = 2.0 * cross / den
        radius = 1.0 / np.maximum(kap, 1e-5)
        at = L[k]
        obs_d = np.array([d for d, m in obs_all], dtype=float)
        if len(obs_d):
            rel = obs_d[None, :] - at[:, None]
            near_fast = ((rel >= -self.FAST_CORNER_OBS_BEFORE) & (rel <= self.FAST_CORNER_OBS_AFTER)).any(axis=1)
            near_brake = ((rel >= -self.CLEAR_BRAKE_OBS_BEFORE) & (rel <= self.FAST_CORNER_OBS_AFTER)).any(axis=1)
        else:
            near_fast = np.zeros(len(k), dtype=bool)
            near_brake = np.zeros(len(k), dtype=bool)
        grip = np.where((radius >= self.FAST_CORNER_RADIUS) & ~near_fast, self.FAST_CORNER_GRIP, self.LINE_GRIP)
        decel = np.where(near_brake, self.BRAKE_DECEL, self.CLEAR_BRAKE_DECEL)
        v = np.sqrt(grip * radius)
        v = np.maximum(v, self.MIN_CORNER_SPEED / 3.6)
        allowed = np.sqrt(v * v + 2.0 * decel * L[k - c])
        return float(_clamp(float(allowed.min()) * 3.6, self.MIN_CORNER_SPEED, self.MAX_SPEED))


    def compute_target_speed(self, speed, angles, obs_near=(), obs_all=(), from_dist=0.0):
        """전방 코너 곡률과 감속 거리로 지금 낼 수 있는 최대 속도(km/h).
        from_dist: 이 거리보다 앞(가까운) 코너는 보지 않는다 (LJA: 레이싱 라인 모드에서 장애물 쪽 코너만 볼 때)."""
        if len(angles) < 2:
            return self.MAX_SPEED
        target_mps = self.MAX_SPEED / 3.6
        n = len(angles)
        for i in range(n - 1):
            j = min(i + 3, n - 1)
            span = j - i
            if span <= 0 or 10.0 * (i + 1) < from_dist:
                continue
            turn = abs(_angle_diff(angles[j], angles[i])) / span   # 10m당 꺾이는 각도
            if turn < 1.0:
                continue
            radius = 10.0 / math.radians(turn)
            dist = 10.0 * (i + 1)
            grip = self.CORNER_GRIP
            if radius >= self.FAST_CORNER_RADIUS and not any(
                    dist - self.FAST_CORNER_OBS_BEFORE <= d <= dist + self.FAST_CORNER_OBS_AFTER for d, m in obs_all):
                grip = self.FAST_CORNER_GRIP
            decel = self.BRAKE_DECEL
            if not any(dist - self.CLEAR_BRAKE_OBS_BEFORE <= d <= dist + self.FAST_CORNER_OBS_AFTER for d, m in obs_all):
                decel = self.CLEAR_BRAKE_DECEL
            corner_mps = math.sqrt(grip * radius)
            corner_mps = max(corner_mps, self.MIN_CORNER_SPEED / 3.6)
            allowed = math.sqrt(corner_mps * corner_mps + 2.0 * decel * dist)
            if allowed < target_mps:
                target_mps = allowed
        # 헤어핀 + 장애물: 10m 한 구간에서 크게 꺾이고(차 위치~10m 구간 포함) 근처에 장애물이 있으면
        # 그 구간 반경으로 따로 감속. 출구에서 덜 돌아 장애물에 부딪히는 것을 막는다.
        # (claude-15/26/30: 23.6%·35.9%·64.9% 헤어핀 출구 장애물 충돌이 주행 간 차이의 대부분.
        #  모든 헤어핀에 적용한 claude-24는 충돌 0이지만 장애물 없는 헤어핀까지 느려져 손해)
        if not obs_near:
            return _clamp(target_mps * 3.6, self.MIN_CORNER_SPEED, self.MAX_SPEED)
        pts = [0.0] + list(angles)
        for i in range(len(pts) - 1):
            seg_signed = _angle_diff(pts[i + 1], pts[i])
            seg = abs(seg_signed)
            if seg < self.HAIRPIN_TURN:
                continue
            turn_sign = 1.0 if seg_signed > 0 else -1.0
            # 장애물이 그 헤어핀 안이나 출구(구간 시작 -10m ~ +HAIRPIN_EXIT m)에 있을 때만
            # (claude-45: 80m 안에 장애물만 있으면 모든 급코너를 감속해 충돌 0이지만 222초,
            #  claude-46: 감속을 빼면 23.6·64.9·68.3% 헤어핀 출구 장애물 충돌, 나머지는 211초 페이스)
            start = 10.0 * i
            # 출구 바깥쪽(꺾이는 반대편) 장애물만: 출구에서 차가 바깥으로 밀리는 쪽
            if not any(start - 10.0 <= d <= start + self.HAIRPIN_EXIT and m * turn_sign < 0.0
                       for d, m in obs_near):
                continue
            radius = 10.0 / math.radians(seg)
            corner_mps = max(math.sqrt(self.HAIRPIN_GRIP * radius), self.MIN_CORNER_SPEED / 3.6)
            allowed = math.sqrt(corner_mps * corner_mps + 2.0 * self.BRAKE_DECEL * 10.0 * i)
            if allowed < target_mps:
                target_mps = allowed
        return _clamp(target_mps * 3.6, self.MIN_CORNER_SPEED, self.MAX_SPEED)

    def speed_control(self, speed, target_speed):
        diff = target_speed - speed
        if diff > self.SPEED_DEADBAND:
            return 1.0, 0.0
        if diff >= -self.SPEED_DEADBAND:
            return 0.6, 0.0
        brake = _clamp((-diff) * self.BRAKE_GAIN, 0.1, 1.0)
        return 0.0, brake

    def update_heading(self, speed, moving_angle, moving_forward):
        """달리는 중일 때만 도로 대비 차 방향(도)을 갱신. 역주행이면 180도 쪽으로 환산."""
        if speed > self.HEADING_MIN_SPEED:
            if moving_forward:
                self.heading_est = moving_angle
            else:
                self.heading_est = -(180.0 - abs(moving_angle)) if moving_angle >= 0 else (180.0 - abs(moving_angle))

    def recovery(self, speed, collided, steering, throttle, brake, to_middle, moving_angle):
        """벽·장애물에 막혀 멈추면 잠시 후진했다가 다시 출발."""
        if self.reverse_count > 0:
            self.reverse_count -= 1
            if self.reverse_count == 0:
                self.stuck_count = 0
            return self.reverse_steer, self.REVERSE_THROTTLE, 0.0

        if not self.has_started:
            return steering, throttle, brake

        if abs(speed) < self.STUCK_SPEED and throttle > 0:
            self.stuck_count += 1
        elif collided and abs(speed) < self.STUCK_SPEED * 3:
            self.stuck_count += 3
        else:
            self.stuck_count = 0

        if self.stuck_count >= self.STUCK_TICKS:
            self.reverse_count = self.REVERSE_TICKS
            # 후진 중 steering +1 이면 차 머리가 왼쪽으로 돈다.
            # 멈춘 순간의 moving_angle은 믿을 수 없어서, 마지막으로 달리던 때의 방향(heading_est)을 쓴다.
            if abs(self.heading_est) > 10.0:
                self.reverse_steer = 1.0 if self.heading_est > 0 else -1.0
            else:
                self.reverse_steer = 0.6 if to_middle > 0 else -0.6
            self.stuck_count = 0
            return self.reverse_steer, self.REVERSE_THROTTLE, 0.0

        return steering, throttle, brake

    # ============================
    # If you have NOT changed the <settings.json> file
    # ===> player_name = ""
    #
    # If you changed the <settings.json> file
    # ===> player_name = "My car name" (specified in the json file)  ex) Car1
    # ============================
    def set_player_name(self):
        player_name = ""
        return player_name


def _num(value, default=0.0):
    try:
        v = float(value)
    except (TypeError, ValueError):
        return default
    if v != v or v in (float("inf"), float("-inf")):
        return default
    return v


def _finite(v):
    return v == v and v not in (float("inf"), float("-inf"))


def _path_point(angles, dist):
    """도로 좌표계(현재 도로 방향 x, 오른쪽 y)에서 중앙선을 따라 dist m 간 점과 그 점의 도로 방향(rad)."""
    x = y = 0.0
    h_prev = 0.0
    remain = dist
    for a in angles:
        h = math.radians(a)
        hm = 0.5 * (h_prev + h)
        step = min(10.0, remain)
        x += step * math.cos(hm)
        y += step * math.sin(hm)
        remain -= step
        if remain <= 0.0:
            return x, y, h_prev + (h - h_prev) * (step / 10.0)
        h_prev = h
    x += remain * math.cos(h_prev)
    y += remain * math.sin(h_prev)
    return x, y, h_prev


def _clamp(v, lo, hi):
    if v != v:
        return 0.0
    return lo if v < lo else hi if v > hi else v


def _interp(x, xs, ys):
    return float(np.interp(x, xs, ys))


def _angle_diff(a, b):
    d = a - b
    while d > 180.0:
        d -= 360.0
    while d < -180.0:
        d += 360.0
    return d


if __name__ == '__main__':
    print("[MyCar] Start Bot! (PYTHON)")

    client = DrivingClient()
    return_code = client.run()

    print("[MyCar] End Bot! (PYTHON)")

    exit(return_code)
