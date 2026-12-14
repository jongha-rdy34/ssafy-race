import math

from DrivingInterface.drive_controller import DrivingController


# ===================================================================== #
#  LJA 버전 주행 봇
#
#  접근: 센서 값으로 "전방 200m 도로 중앙선"을 차 기준 좌표계에 다시 그린 뒤,
#        - 조향: 그 선 위의 한 점(+목표 횡위치)을 따라가는 pure pursuit
#        - 속도: 앞 코너들의 반경 -> 코너 속도 -> 감속 거리로 지금 낼 수 있는 속도
#        - 장애물: 도로 폭을 0.25m 간격으로 훑어 비어 있는 자리 중 비용이 가장 낮은 곳
#        - 복구: 밀고 있는데 멈춰 있으면 짧게 후진 후 재출발
#
#  좌표계(모두 현재 구간 방향 기준): x = 도로 진행 방향(m), y = 오른쪽 +(m),
#  각도 = 오른쪽 +(도). to_middle, moving_angle, track_forward_angles와 같은 부호다.
# ===================================================================== #


def _clamp(value, lower, upper):
    return max(lower, min(upper, value))


def _finite_or(value, fallback):
    try:
        v = float(value)
    except (TypeError, ValueError):
        return fallback
    if math.isnan(v) or math.isinf(v):
        return fallback
    return v


def _wrap180(angle):
    """각도를 -180 ~ 180 범위로 맞춘다."""
    return (angle + 180.0) % 360.0 - 180.0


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

        # ---------- 트랙 해석 ----------
        self.SEGMENT_LEN = 10.0         # track_forward_angles 한 구간 길이(m). 상세가이드 "한개의 구간은 10m"
        self.CAR_HALF_WIDTH = 1.25      # half_road_limit에 이미 더해진 차 절반 폭(m). 상세가이드 "About road width"
        self.EDGE_MARGIN = 1.5          # 차 중심이 도로 끝(차 전체가 도로 안인 위치)보다 더 안쪽에 머물 여유(m)

        # ---------- 조향 (pure pursuit) ----------
        self.LOOK_BASE = 6.0            # 전방 주시 거리 = LOOK_BASE + LOOK_TIME * 속도(m/s)
        self.LOOK_TIME = 0.5
        self.LOOK_MIN = 6.0
        self.LOOK_MAX = 35.0
        self.WHEELBASE = 2.7            # (추정) 축간거리(m). 시뮬레이터에서 조향이 약하면 키운다
        self.MAX_STEER_DEG = 40.0       # (추정) steering=1일 때 앞바퀴 각도. 조향이 과하면 키운다
        self.LINE_GAIN = 0.0            # 레이싱 라인: 앞 코너 각도 1도당 안쪽으로 붙을 거리(m). 0 = 중앙선 주행
        self.LINE_MAX = 5.0             # 레이싱 라인 최대 이동(m)
        self.LINE_AHEAD = 15.0          # 주시점 앞뒤로 이 범위의 방향 변화를 코너로 본다(m)
        self.LINE_BEHIND = 5.0

        # ---------- 속도 ----------
        self.MAX_SPEED_KMH = 150.0      # 직선 최고 속도
        self.CORNER_MIN_KMH = 20.0      # 코너 속도 계산값의 하한(아무리 급해도 이 속도까지는 허용)
        self.LAT_ACCEL = 7.0            # 코너 허용 횡가속도(m/s^2). 코너 속도 = sqrt(LAT_ACCEL * 반경)
        self.RADIUS_BONUS = 4.0         # 넓은 도로에서 코너를 실제보다 크게 도는 만큼 반경에 더함(m). 안쪽으로 붙어 돌면 줄어듦
        self.MIN_RADIUS = 4.0           # 코너 반경 계산값의 하한(m)
        self.CURVE_WINDOW = 0           # 꼭짓점 앞뒤 몇 개의 꺾임을 합쳐 반경을 계산할지 (0 = 꼭짓점 하나씩, 반경 = 10m / 꺾인 각)
        self.MIN_TURN_DEG = 3.0         # 이보다 작은 꺾임은 직선으로 본다
        self.BRAKE_DECEL = 5.0          # 감속 계획용 감속도(m/s^2). 고속 brake 지연(OT 팁) 때문에 보수적으로
        self.REACTION_TIME = 0.4        # brake가 실제로 듣기까지의 시간(s)
        self.THROTTLE_HOLD = 0.4        # 목표 속도와 같을 때 throttle
        self.THROTTLE_GAIN = 0.1        # 목표보다 1km/h 느릴 때마다 더하는 throttle
        self.BRAKE_DEADBAND = 2.0       # 목표보다 이만큼(km/h) 빠를 때부터 brake
        self.BRAKE_GAIN = 0.15          # 그 이상 1km/h마다 더하는 brake (약 9km/h 초과면 brake 1)
        self.STEER_THROTTLE_CUT = 0.4   # 후륜구동: |steering|=1이면 throttle을 이 비율만큼 줄임
        self.STEER_CUT_MIN_KMH = 40.0   # 이 속도 이상에서만 위 규칙 적용

        # ---------- 장애물 ----------
        self.OBS_HALF_WIDTH = 1.0       # 상세가이드: 장애물 폭 2m (to_middle ±1m)
        self.OBS_MARGIN = 0.8           # 장애물 옆을 지날 때 차 옆면과의 여유(m)
        self.OBS_MIN_MARGIN = 0.3       # 평소 여유로 지나갈 틈이 없을 때 줄여 쓰는 최소 여유(m)
        self.TIGHT_KMH = 30.0           # 그렇게 좁은 틈을 지날 때 속도
        self.OBS_SOFT_MARGIN = 0.5      # 가능하면 위 여유보다 이만큼 더 떨어져 지나감(비용으로만 반영, m)
        self.OBS_CORNER_MARGIN = 1.0    # 코너 안 장애물은 라인을 덜 정확히 따라가므로 위 '가능하면' 여유를 더 늘림(90도 기준, m)
        self.OBS_RANGE_MIN = 60.0       # 장애물을 보는 거리 = 속도(m/s) * OBS_RANGE_TIME, 이 범위로 제한
        self.OBS_RANGE_TIME = 3.0
        self.OBS_RANGE_MAX = 120.0
        self.OBS_BEHIND = 4.0           # 차 옆을 지나는 중인 장애물(dist 음수)도 이만큼은 계속 피함(m)
        self.OBS_FRONT_GAP = 3.5        # 차 중심~앞범퍼(약 2.4m) + 장애물 앞뒤 반 길이. 회피 가능 거리 계산용
        self.STATION_GAP = 7.0          # 앞뒤 간격이 이보다 좁은 장애물들은 사이로 못 빠지므로 한 관문으로 묶음(m)
        self.MAX_STATIONS = 4           # 한 번에 계획하는 관문 수
        self.AVOID_LAT_ACCEL = 5.0      # 회피할 때 쓰는 횡가속도(m/s^2). 회피 속도 상한 계산용
        self.AVOID_LOOK_RATIO = 0.8     # 회피 중 주시 거리 = min(장애물 거리 * 이 비율, 장애물 거리 - OBS_FRONT_GAP)
        self.AVOID_LOOK_MIN = 3.0       # 회피 중 주시 거리 하한(m)
        self.AVOID_MIN_KMH = 8.0        # 회피 속도 상한의 바닥 (이보다 느리게 하면 막힘 판정과 겹침)
        self.COMMIT_DIST = 15.0         # 첫 관문이 이만큼 가까우면 이미 고른 위치를 바꾸지 않음
        self.HOLD_DIST = 6.0            # 장애물이 목록에서 사라진 뒤에도 이만큼 더 회피 위치 유지(m)
        self.BLOCKED_KMH = 20.0         # 지나갈 틈이 없을 때 속도
        self.LANE_STEP = 0.5            # 후보 횡위치 간격(m)
        self.W_BLOCK = 1000.0           # 비용: 틈이 없을 때 장애물과 겹치는 정도
        self.W_PREF = 1.0               # 비용: 원래 가려던 라인에서 벗어남(m당)
        self.W_MOVE = 1.5               # 비용: 옆으로 움직이는 거리(m당)
        self.W_SLOPE = 200.0            # 비용: (옆 이동/구간 길이)^2. 짧은 거리에서 크게 비키는 회피를 피함
        self.W_KEEP = 2.0               # 비용: 직전 회피 위치에서 바뀜(m당). 좌우로 왔다 갔다 방지
        self.W_EDGE = 20.0              # 비용: 평소 한계(도로 끝에서 EDGE_MARGIN)보다 바깥으로 나감(m당)
        self.W_SOFT = 10.0              # 비용: '가능하면' 여유(OBS_SOFT_MARGIN 등) 안으로 들어간 거리의 제곱(m^2당)
        self.W_INSIDE = 2.0             # 비용: 코너 안에 있는 관문을 코너 안쪽으로 지남(m당, 90도 코너 기준)
        self.MIN_WEAVE_RADIUS = 15.0    # 관문 사이 S자 이동의 최소 반경(m). 구간 길이 L이면 옆으로 L^2/(4R)까지만 이동 가능
        self.W_INFEASIBLE = 500.0       # 비용: 위 한계를 넘는 이동

        # ---------- 상대 차 (배틀 연습용, 타임어택에는 없음) ----------
        self.OPP_HALF_WIDTH = 1.25      # 상대 차 절반 폭(m)
        self.OPP_RANGE = 40.0           # 앞 이 거리 안의 상대 차를 장애물처럼 피함
        self.OPP_FASTER_KMH = 5.0       # 나보다 이만큼 이상 빠른 앞차는 무시

        # ---------- 복구 ----------
        self.START_SPEED_KMH = 10.0     # 한 번이라도 이 속도를 넘어야 '출발함'으로 보고 멈춤 감지 시작
        self.STUCK_SPEED_KMH = 3.0      # throttle을 주는데 이보다 느리면 막힌 것
        self.STUCK_TICKS = 4            # 막힘 판정 틱 수. drive_controller는 speed가 10틱 같으면 출발점으로 reset하므로 그보다 짧게
        self.REVERSE_THROTTLE = 0.7
        self.REVERSE_STEER_GAIN = 2.0   # 후진 조향 = -(전진 조향) * 이 값. 짧게 물러나는 동안 차 앞을 충분히 돌리려고 키움
        self.REVERSE_DIST = 4.0         # 이만큼 물러나면 다시 전진(m)
        self.REVERSE_MAX_TICKS = 20
        self.RETRY_WINDOW_TICKS = 50    # 후진 후 이 틱 안에 또 막히면 후진 조향 방향을 반대로
        self.RECOVER_TICKS = 20         # 후진 뒤 천천히 달리는 틱 수
        self.RECOVER_KMH = 35.0
        self.WRONG_WAY_DEG = 100.0      # 목표 방향과 이 각도 이상 어긋나면 역방향으로 보고 천천히 돈다
        self.WRONG_WAY_KMH = 15.0
        self.FACING_MIN_KMH = 3.0       # 이보다 느리면 moving_angle을 믿지 않고 직전 방향을 씀

        # ---------- 상태 ----------
        self.lja_started = False
        self.lja_mode = "drive"
        self.lja_tick = 0
        self.lja_prev_throttle = 0.0
        self.lja_facing = 0.0
        self.lja_stuck_ticks = 0
        self.lja_rev_ticks = 0
        self.lja_rev_dist = 0.0
        self.lja_rev_sign = 1.0
        self.lja_last_reverse_tick = -10000
        self.lja_recover_ticks = 0
        self.lja_avoid_y = None
        self.lja_hold_dist = 0.0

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

        steering, throttle, brake, debug = self._lja_control(sensing_info)

        car_controls.steering = _clamp(_finite_or(steering, 0.0), -1.0, 1.0)
        car_controls.throttle = _clamp(_finite_or(throttle, 0.0), -1.0, 1.0)
        car_controls.brake = _clamp(_finite_or(brake, 0.0), 0.0, 1.0)
        self.lja_prev_throttle = car_controls.throttle

        if self.is_debug:
            print("[LJA] prog {:6.2f} spd {:6.1f} tgt {:6.1f} mid {:6.2f} ty {:6.2f} ang {:6.1f} "
                  "| st {:5.2f} th {:5.2f} br {:4.2f} | {}".format(
                      _finite_or(sensing_info.lap_progress, 0.0), _finite_or(sensing_info.speed, 0.0),
                      debug[0], _finite_or(sensing_info.to_middle, 0.0), debug[1], debug[2],
                      car_controls.steering, car_controls.throttle, car_controls.brake, debug[3]))

        #
        # Editing area ends
        # ==========================================================#
        return car_controls

    # ================================================================= #
    #  LJA custom methods
    # ================================================================= #
    def _lja_control(self, si):
        speed_kmh = _finite_or(si.speed, 0.0)
        speed_abs = abs(speed_kmh)
        v = speed_abs / 3.6
        to_middle = _finite_or(si.to_middle, 0.0)
        road_half = max(1.0, self.half_road_limit - self.CAR_HALF_WIDTH)
        y_limit = max(0.0, road_half - self.EDGE_MARGIN)
        self.lja_tick += 1

        if speed_abs > self.START_SPEED_KMH:
            self.lja_started = True

        path = self._lja_build_path(si, to_middle)
        facing = self._lja_facing(si, speed_kmh)

        # 1) 목표 횡위치: 레이싱 라인, 장애물이 있으면 회피 위치
        look = _clamp(self.LOOK_BASE + self.LOOK_TIME * v, self.LOOK_MIN, self.LOOK_MAX)
        y_line = _clamp(self._lja_line_offset(path, look), -y_limit, y_limit)
        avoid_y, speed_cap, avoid_look = self._lja_avoid(si, path, to_middle, y_line, y_limit, speed_kmh, v, facing)
        target_y = y_line if avoid_y is None else avoid_y
        if avoid_look is not None:
            look = min(look, avoid_look)
        tag = "line" if avoid_y is None else "avoid"

        # 2) 조향
        steering, heading_err, curvature = self._lja_pursuit(path, look, target_y, to_middle, facing)

        # 3) 속도: 앞 코너 계획 + 장애물 상한 + 지금 돌고 있는 곡률에서 낼 수 있는 속도
        target_kmh = min(self._lja_plan_speed(path, v, target_y), speed_cap)
        if curvature > 1e-4:
            target_kmh = min(target_kmh, 3.6 * math.sqrt(self.LAT_ACCEL / curvature))
        if abs(heading_err) > self.WRONG_WAY_DEG:
            target_kmh = min(target_kmh, self.WRONG_WAY_KMH)
            tag = "wrongway"
        if self.lja_recover_ticks > 0:
            self.lja_recover_ticks -= 1
            target_kmh = min(target_kmh, self.RECOVER_KMH)
            tag = "recover"
        throttle, brake = self._lja_speed_control(target_kmh, speed_kmh, steering)

        # 4) 막힘 복구 (위 결과를 덮어쓸 수 있음)
        steering, throttle, brake, reversing = self._lja_recovery(si, speed_abs, steering, throttle, brake)
        if reversing:
            tag = "reverse"

        return steering, throttle, brake, (target_kmh, target_y, heading_err, tag)

    def _lja_build_path(self, si, to_middle):
        """전방 도로 중앙선을 꺾은선으로 복원한다.

        반환: (S, X, Y, H)
          S[k], X[k], Y[k]: k번째 꼭짓점의 중앙선 누적 거리와 좌표. 꼭짓점 0은 차를 중앙선에 수직으로 내린 점.
          H[k]: 꼭짓점 k -> k+1 구간의 방향(도, 연속되게 펼친 값). H[0] = 0 (현재 구간).
        """
        seg = self.SEGMENT_LEN
        angles = list(si.track_forward_angles or [])
        dists = list(si.distance_to_way_points or [])

        # 다음 way-point까지 중앙선 방향 거리. 직선거리^2 = 진행거리^2 + to_middle^2
        if dists:
            d_wp = _finite_or(dists[0], seg * 0.5)
            d0 = math.sqrt(max(0.0, d_wp * d_wp - to_middle * to_middle))
            d0 = _clamp(d0, 0.0, seg * 1.5)
        else:
            d0 = seg * 0.5

        S = [0.0, d0]
        X = [0.0, d0]
        Y = [0.0, 0.0]
        H = [0.0]
        heading = 0.0
        for a in angles:
            heading = heading + _wrap180(_finite_or(a, heading) - heading)
            H.append(heading)
            r = math.radians(heading)
            X.append(X[-1] + seg * math.cos(r))
            Y.append(Y[-1] + seg * math.sin(r))
            S.append(S[-1] + seg)
        return S, X, Y, H

    @staticmethod
    def _lja_segment_index(S, s):
        last = len(S) - 2
        for k in range(last, -1, -1):
            if s >= S[k]:
                return k
        return 0

    def _lja_point(self, path, s, lateral):
        """중앙선 거리 s 지점에서 오른쪽으로 lateral만큼 떨어진 점의 (x, y)."""
        S, X, Y, H = path
        k = self._lja_segment_index(S, s)
        r = math.radians(H[k])
        ds = s - S[k]
        x = X[k] + ds * math.cos(r) - lateral * math.sin(r)
        y = Y[k] + ds * math.sin(r) + lateral * math.cos(r)
        return x, y

    def _lja_heading_at(self, path, s):
        S, X, Y, H = path
        return H[self._lja_segment_index(S, s)]

    def _lja_turn_before(self, path, s):
        """중앙선 거리 s 앞에 있는 꼭짓점들에서 꺾인 각의 합(라디안, 오른쪽 +)."""
        S, X, Y, H = path
        total = 0.0
        for k in range(1, len(H)):
            if S[k] >= s:
                break
            total += H[k] - H[k - 1]
        return math.radians(total)

    @staticmethod
    def _lja_offset_len(center_len, turn_rad, y):
        """중앙선 길이 center_len(그 사이 꺾인 각 turn_rad) 구간을 횡위치 y로 달릴 때의 실제 길이.

        반경 R 코너를 안쪽으로 y만큼 붙어 돌면 길이가 R*각 -> (R-y)*각, 즉 y*각 만큼 짧아진다.
        sensing의 dist는 모두 중앙선 기준이라, 안쪽 라인에서는 실제로 남은 거리가 더 짧다.
        """
        if center_len <= 0.0:
            return center_len
        return max(0.2 * center_len, center_len - y * turn_rad)

    def _lja_line_offset(self, path, look):
        """주시점 근처 코너의 안쪽으로 붙는 정도(m). 오른쪽 코너면 +."""
        if self.LINE_GAIN == 0.0:
            return 0.0
        turn = (self._lja_heading_at(path, look + self.LINE_AHEAD)
                - self._lja_heading_at(path, max(0.0, look - self.LINE_BEHIND)))
        return _clamp(self.LINE_GAIN * turn, -self.LINE_MAX, self.LINE_MAX)

    def _lja_facing(self, si, speed_kmh):
        """차가 실제로 바라보는 방향(도로 기준, 도).

        drive_controller는 역방향으로 움직이면 moving_angle을 180도 뒤집어 준다.
        그래서 '후진 중인가'와 '정주행 방향으로 움직이는가'를 같이 봐야 차가 바라보는 방향이 나온다.
          전진 기어 + 정주행  -> moving_angle
          후진 기어 + 역주행  -> moving_angle      (앞을 보고 뒤로 감)
          전진 기어 + 역주행  -> moving_angle+180  (뒤를 보고 앞으로 감 = 돌아섬)
          후진 기어 + 정주행  -> moving_angle+180
        """
        if abs(speed_kmh) < self.FACING_MIN_KMH:
            return self.lja_facing
        reversing = self.lja_prev_throttle < 0.0 or speed_kmh < -0.5
        angle = _finite_or(si.moving_angle, 0.0)
        if bool(si.moving_forward) == reversing:
            angle += 180.0
        self.lja_facing = _wrap180(angle)
        return self.lja_facing

    def _lja_pursuit(self, path, look, target_y, to_middle, facing):
        """주시점을 향하는 pure pursuit 조향.

        반환: (steering, 목표 방향과 차 방향의 차이(도), 주시점까지 가는 원호의 곡률(1/m))
        곡률 = 2*sin(차이)/거리 는 pure pursuit가 그리는 원의 곡률이다. 속도 상한 계산에도 쓴다.
        """
        tx, ty = self._lja_point(path, look, target_y)
        dx = tx
        dy = ty - to_middle
        dist = max(1.0, math.hypot(dx, dy))
        heading_err = _wrap180(math.degrees(math.atan2(dy, dx)) - facing)
        if abs(heading_err) > 90.0:
            steering = 1.0 if heading_err > 0 else -1.0
            curvature = 0.0   # 역방향 처리(WRONG_WAY_KMH)에 맡김
        else:
            curvature = 2.0 * math.sin(math.radians(heading_err)) / dist
            wheel = math.atan(self.WHEELBASE * curvature)
            steering = math.degrees(wheel) / self.MAX_STEER_DEG
            curvature = abs(curvature)
        return steering, heading_err, curvature

    def _lja_plan_speed(self, path, v, target_y):
        """앞 코너마다 '코너 속도 + 남은 거리에서 감속 가능한 만큼'을 계산해 가장 낮은 값을 목표 속도로.

        target_y(목표 횡위치)가 코너 안쪽이면 실제로 도는 반경이 그만큼 작아지므로 반경에서 뺀다.
        (예: 반경 12m 오른쪽 코너를 중앙선 오른쪽 5.5m로 돌면 반경은 약 6.5m)
        """
        S, X, Y, H = path
        best = self.MAX_SPEED_KMH / 3.6
        n = len(H)
        if n < 2:
            return best * 3.6
        turns = [0.0] + [abs(H[k] - H[k - 1]) for k in range(1, n)]   # turns[k]: 꼭짓점 k에서 꺾이는 각
        reaction = v * self.REACTION_TIME
        v_floor = self.CORNER_MIN_KMH / 3.6
        w = self.CURVE_WINDOW
        for k in range(1, n):
            lo = max(1, k - w)
            hi = min(n - 1, k + w)
            total = sum(turns[lo:hi + 1])
            if total < self.MIN_TURN_DEG:
                continue
            span = (hi - lo + 1) * self.SEGMENT_LEN
            radius = span / math.radians(total)
            turn_side = 1.0 if H[hi] - H[lo - 1] >= 0.0 else -1.0   # +1 오른쪽 코너
            inside = turn_side * target_y          # +면 코너 안쪽으로 붙어 도는 거리
            bonus = max(0.0, self.RADIUS_BONUS - max(0.0, inside))   # 안쪽에 붙을수록 코너를 넓게 펼 여유가 줄어듦
            radius = max(self.MIN_RADIUS, radius - inside + bonus)
            v_corner = max(v_floor, math.sqrt(self.LAT_ACCEL * radius))
            dist = max(0.0, self._lja_offset_len(S[k], self._lja_turn_before(path, S[k]), target_y) - reaction)
            v_allow = math.sqrt(v_corner * v_corner + 2.0 * self.BRAKE_DECEL * dist)
            if v_allow < best:
                best = v_allow
        return best * 3.6

    def _lja_speed_control(self, target_kmh, speed_kmh, steering):
        err = target_kmh - speed_kmh
        throttle = _clamp(self.THROTTLE_HOLD + self.THROTTLE_GAIN * err, 0.0, 1.0)
        brake = _clamp((-err - self.BRAKE_DEADBAND) * self.BRAKE_GAIN, 0.0, 1.0)
        if brake > 0.0:
            throttle = 0.0
        if speed_kmh > self.STEER_CUT_MIN_KMH:
            throttle *= 1.0 - self.STEER_THROTTLE_CUT * min(1.0, abs(steering))
        return throttle, brake

    # ---------------- 장애물 ----------------
    def _lja_avoid(self, si, path, to_middle, y_line, y_limit, speed_kmh, v, facing):
        """반환: (회피 목표 횡위치 또는 None, 속도 상한 km/h, 주시 거리 상한 또는 None)"""
        no_cap = float("inf")
        obs_range = _clamp(v * self.OBS_RANGE_TIME, self.OBS_RANGE_MIN, self.OBS_RANGE_MAX)
        side_gap = self.CAR_HALF_WIDTH + self.OBS_MARGIN

        items = []  # (dist, to_middle, 피해야 하는 중심 간 거리)
        for o in (si.track_forward_obstacles or []):
            d = _finite_or(o.get("dist"), None)
            m = _finite_or(o.get("to_middle"), None)
            if d is None or m is None:
                continue
            if -self.OBS_BEHIND <= d <= obs_range:
                items.append((d, m, self.OBS_HALF_WIDTH + side_gap))
        for c in (si.opponent_cars_info or []):
            d = _finite_or(c.get("dist"), None)
            m = _finite_or(c.get("to_middle"), None)
            s = _finite_or(c.get("speed"), 0.0)
            if d is None or m is None:
                continue
            if 0.0 < d <= self.OPP_RANGE and s < speed_kmh + self.OPP_FASTER_KMH:
                items.append((d, m, self.OPP_HALF_WIDTH + side_gap))

        if not items:
            # 장애물이 방금 목록에서 빠졌으면 차 뒷부분이 지나갈 때까지 위치 유지
            if self.lja_avoid_y is not None and self.lja_hold_dist > 0.0:
                self.lja_hold_dist -= v * 0.1
                return self.lja_avoid_y, no_cap, None
            self.lja_avoid_y = None
            return None, no_cap, None

        # 앞뒤로 STATION_GAP 안에 붙어 있는 장애물은 사이로 빠질 수 없으니 한 '관문'으로 묶는다
        items.sort(key=lambda it: it[0])
        stations = []   # [거리, [(to_middle, gap), ...]]
        for d, m, gap in items:
            if stations and d - stations[-1][0] <= self.STATION_GAP:
                stations[-1][1].append((m, gap))
            elif len(stations) < self.MAX_STATIONS:
                stations.append([d, [(m, gap)]])
        nearest = stations[0][0]
        # 후보 횡위치는 차 몸체가 도로 안에 있는 끝까지 본다. y_limit 밖은 비용(W_EDGE)으로만 막는다
        road_half = max(1.0, self.half_road_limit - self.CAR_HALF_WIDTH)
        y_wide = max(y_limit, road_half - self.CAR_HALF_WIDTH)
        y_now = _clamp(to_middle, -y_wide, y_wide)
        prev = self.lja_avoid_y
        lanes = self._lja_lanes(y_wide)

        # 관문이 코너 안에 있으면 그 코너가 몇 도, 어느 쪽으로 꺾이는지 (+ 오른쪽), 코너면 여유를 더 둔다
        # 그리고 차~관문 사이에서 꺾인 각(실제 거리 보정용)
        for st in stations:
            turn = (self._lja_heading_at(path, st[0] + self.SEGMENT_LEN)
                    - self._lja_heading_at(path, max(0.0, st[0] - self.SEGMENT_LEN)))
            st.append(turn)
            st.append(self._lja_turn_before(path, st[0]))
            # 평소 여유로는 지나갈 틈이 없으면, 최소 여유로 줄이고 그 관문은 천천히(TIGHT_KMH) 지난다
            tight = not self._lja_has_gap(st[1], lanes)
            if tight:
                shrink = self.OBS_MARGIN - self.OBS_MIN_MARGIN
                st[1] = [(m, gap - shrink) for m, gap in st[1]]
            st.append(tight)
        prev_ok = prev is not None and self._lja_overlap(prev, stations[0][1]) == 0.0
        ys = self._lja_plan_lanes(stations, lanes, y_now, y_line, y_limit, prev if prev_ok else None,
                                  commit=prev_ok and nearest < self.COMMIT_DIST)
        best = ys[0]
        self.lja_avoid_y = best
        self.lja_hold_dist = self.HOLD_DIST

        if self._lja_overlap(best, stations[0][1]) > 0.0:
            return best, self.BLOCKED_KMH, None

        # 속도 상한: 각 관문 사이에서 옆으로 비켜야 하는 거리를 그 구간 길이 안에 해낼 수 있는 속도
        # (횡가속 a로 가속 후 감속하면) 거리 d 동안 옆으로 shift만큼 -> v <= d/2 * sqrt(a/shift)
        cap = no_cap
        reaction = v * self.REACTION_TIME
        # 차가 비켜야 할 방향과 반대로 비스듬히 달리고 있으면, 그 옆 속도를 멈추는 동안 더 밀려나는 거리도 더한다
        v_lat = v * math.sin(math.radians(facing))     # 도로 기준 옆 속도(m/s), + 오른쪽
        y_from, s_from, t_from, run_len = y_now, 0.0, 0.0, 0.0
        for j, (d, obs, _turn, t_d, tight) in enumerate(stations):
            leg_len = self._lja_offset_len(d - s_from, t_d - t_from, 0.5 * (y_from + ys[j]))
            shift = self._lja_required_shift(y_from, ys[j], obs)
            if j == 0 and shift > 0.05 and (ys[0] - y_now) * v_lat < 0.0:
                shift += v_lat * v_lat / (2.0 * self.AVOID_LAT_ACCEL)
            if shift > 0.05:
                d_eff = max(1.0, leg_len - (self.OBS_FRONT_GAP if j == 0 else 2.0 * self.OBS_FRONT_GAP))
                v_leg = (d_eff / 2.0) * math.sqrt(self.AVOID_LAT_ACCEL / shift)
                if j > 0:   # 앞 관문까지 가는 동안 감속할 수 있다
                    v_leg = math.sqrt(v_leg * v_leg + 2.0 * self.BRAKE_DECEL * max(0.0, run_len - reaction))
                cap = min(cap, max(self.AVOID_MIN_KMH, 3.6 * v_leg))
            if tight:
                v_t = self.TIGHT_KMH / 3.6
                front = max(0.0, run_len + leg_len - self.OBS_FRONT_GAP - reaction)
                cap = min(cap, 3.6 * math.sqrt(v_t * v_t + 2.0 * self.BRAKE_DECEL * front))
            run_len += max(0.0, leg_len)
            y_from, s_from, t_from = ys[j], d, t_d

        # 아직 비켜야 하면 주시점을 '앞범퍼가 장애물 앞면에 닿는 지점'보다 가깝게 둔다.
        # pure pursuit는 주시점을 지나는 원호를 그리므로, 그 지점에서 이미 목표 횡위치에 있게 된다.
        avoid_look = None
        if nearest > 0.0 and self._lja_required_shift(y_now, best, stations[0][1]) > 0.05:
            avoid_look = max(self.AVOID_LOOK_MIN,
                             min(nearest * self.AVOID_LOOK_RATIO, nearest - self.OBS_FRONT_GAP))
        return best, cap, avoid_look

    def _lja_lanes(self, y_limit):
        steps = int(2.0 * y_limit / self.LANE_STEP)
        lanes = [-y_limit + i * self.LANE_STEP for i in range(steps + 1)]
        if lanes[-1] < y_limit:
            lanes.append(y_limit)
        return lanes

    @staticmethod
    def _lja_overlap_sq(y, obs, extra):
        """'가능하면' 여유 안으로 들어간 정도의 제곱합. 제곱이라 좁은 틈에서는 한가운데가 가장 싸다."""
        total = 0.0
        for m, gap in obs:
            o = gap + extra - abs(y - m)
            if o > 0.0:
                total += o * o
        return total

    @staticmethod
    def _lja_overlap(y, obs, extra=0.0):
        """횡위치 y에서 관문 장애물들과 겹치는 정도(m). 0이면 지나갈 수 있음. extra는 여유를 더 잡을 때."""
        return sum(max(0.0, gap + extra - abs(y - m)) for m, gap in obs)

    def _lja_has_gap(self, obs, lanes):
        """이 관문에 평소 여유로 지나갈 수 있는 횡위치가 하나라도 있나."""
        for y in lanes + self._lja_gap_edges(obs, lanes):
            if self._lja_overlap(y, obs) == 0.0:
                return True
        return False

    @staticmethod
    def _lja_gap_edges(obs, lanes):
        """장애물 바로 옆 경계 위치들. 격자가 좁은 틈을 놓치지 않도록 후보에 더한다."""
        edges = []
        for m, gap in obs:
            for y in (m - gap - 0.01, m + gap + 0.01):
                if lanes[0] <= y <= lanes[-1]:
                    edges.append(y)
        return edges

    def _lja_plan_lanes(self, stations, lanes, y_now, y_line, y_limit, prev, commit):
        """관문마다 지나갈 횡위치를 동적계획법으로 고른다. 반환: 관문별 횡위치 리스트.

        비용 = 원래 라인에서 벗어난 정도 + 옆으로 움직인 거리 + (움직임/구간길이)^2 (급한 회피일수록 큼)
        첫 관문에는 직전 선택을 유지하는 비용을 더하고, 가까우면(commit) 직전 선택만 허용한다.
        """
        layer = [(y_now, 0.0, -1)]   # (횡위치, 누적비용, 이전 층 인덱스)
        layers = []
        s_from, t_from = 0.0, 0.0
        for j, (d, obs, turn, t_d, _tight) in enumerate(stations):
            soft_extra = self.OBS_SOFT_MARGIN + self.OBS_CORNER_MARGIN * min(1.0, abs(turn) / 90.0)
            if j == 0 and commit:
                cands = [prev]
            else:
                pool = lanes + self._lja_gap_edges(obs, lanes)
                cands = [y for y in pool if self._lja_overlap(y, obs) == 0.0]
            if not cands:   # 빈 틈이 없으면 가장 덜 겹치는 곳
                cands = [min(lanes, key=lambda y: self._lja_overlap(y, obs))]
            center_len = d - s_from
            turn_rad = t_d - t_from
            front = self.OBS_FRONT_GAP if j == 0 else 2.0 * self.OBS_FRONT_GAP
            new_layer = []
            for y in cands:
                base = self.W_PREF * abs(y - y_line) + self.W_BLOCK * self._lja_overlap(y, obs)
                base += self.W_SOFT * self._lja_overlap_sq(y, obs, soft_extra)
                base += self.W_EDGE * max(0.0, abs(y) - y_limit)
                inside = y if turn > 0 else -y      # 코너 안쪽으로 붙는 거리 -> 도는 반경이 작아져 느려짐
                base += self.W_INSIDE * max(0.0, inside) * min(1.0, abs(turn) / 90.0)
                if j == 0 and prev is not None:
                    base += self.W_KEEP * abs(y - prev)
                best_c, best_k = float("inf"), 0
                for k, (py, pc, _) in enumerate(layer):
                    gap_len = max(1.0, self._lja_offset_len(center_len, turn_rad, 0.5 * (y + py)) - front)
                    max_shift = gap_len * gap_len / (4.0 * self.MIN_WEAVE_RADIUS)
                    dy = abs(y - py)
                    slope = dy / gap_len
                    c = pc + self.W_MOVE * dy + self.W_SLOPE * slope * slope
                    if dy > max_shift:   # 이 구간 길이로는 못 그리는 S자
                        c += self.W_INFEASIBLE
                    if c < best_c:
                        best_c, best_k = c, k
                new_layer.append((y, base + best_c, best_k))
            layers.append(new_layer)
            layer = new_layer
            s_from, t_from = d, t_d
        k = min(range(len(layer)), key=lambda i: layer[i][1])
        ys = [0.0] * len(layers)
        for j in range(len(layers) - 1, -1, -1):
            ys[j] = layers[j][k][0]
            k = layers[j][k][2]
        return ys

    @staticmethod
    def _lja_required_shift(y_now, y_goal, obs):
        """지금 위치가 관문의 막힌 구간 안이면, 목표 쪽 끝까지 비켜야 하는 거리(m)."""
        spans = sorted((m - gap, m + gap) for m, gap in obs)
        merged = []
        for lo, hi in spans:
            if merged and lo <= merged[-1][1]:
                merged[-1][1] = max(merged[-1][1], hi)
            else:
                merged.append([lo, hi])
        for lo, hi in merged:
            if lo < y_now < hi:
                return (hi - y_now) if y_goal >= y_now else (y_now - lo)
        return 0.0

    # ---------------- 복구 ----------------
    def _lja_recovery(self, si, speed_abs, steering, throttle, brake):
        """반환: (steering, throttle, brake, 후진 중인가)

        후진할 때는 조향 효과가 반대라서(앞바퀴를 왼쪽으로 꺾고 후진하면 차 앞이 오른쪽으로 돈다)
        전진용 조향의 부호를 뒤집어 쓴다. 그러면 후진하는 동안 차 앞이 가려던 방향으로 돌아간다.
        """
        if self.lja_mode == "reverse":
            self.lja_rev_ticks += 1
            self.lja_rev_dist += speed_abs / 3.6 * 0.1
            blocked_behind = self.lja_rev_ticks > 5 and speed_abs < 1.0
            if (self.lja_rev_dist >= self.REVERSE_DIST or self.lja_rev_ticks >= self.REVERSE_MAX_TICKS
                    or blocked_behind):
                self.lja_mode = "drive"
                self.lja_recover_ticks = self.RECOVER_TICKS
                self.lja_stuck_ticks = 0
                return steering, throttle, brake, False
            return _clamp(-steering * self.lja_rev_sign * self.REVERSE_STEER_GAIN, -1.0, 1.0), -self.REVERSE_THROTTLE, 0.0, True

        pushing = self.lja_prev_throttle > 0.2
        if self.lja_started and pushing and speed_abs < self.STUCK_SPEED_KMH:
            self.lja_stuck_ticks += 1
            if si.collided:
                self.lja_stuck_ticks += 1
        else:
            self.lja_stuck_ticks = 0

        if self.lja_stuck_ticks >= self.STUCK_TICKS:
            if self.lja_tick - self.lja_last_reverse_tick < self.RETRY_WINDOW_TICKS:
                self.lja_rev_sign = -self.lja_rev_sign
            else:
                self.lja_rev_sign = 1.0
            self.lja_last_reverse_tick = self.lja_tick
            self.lja_mode = "reverse"
            self.lja_rev_ticks = 0
            self.lja_rev_dist = 0.0
            self.lja_stuck_ticks = 0
            self.lja_avoid_y = None
            return _clamp(-steering * self.lja_rev_sign * self.REVERSE_STEER_GAIN, -1.0, 1.0), -self.REVERSE_THROTTLE, 0.0, True

        return steering, throttle, brake, False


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


if __name__ == '__main__':
    print("[MyCar] Start Bot! (PYTHON)")

    client = DrivingClient()
    return_code = client.run()

    print("[MyCar] End Bot! (PYTHON)")

    exit(return_code)
