"""싸피레이스 my_car.py 오프라인 스모크 테스트 (시뮬레이터 없이, 어느 OS에서나)

사용법:
    python smoke_test.py my_car.py [--half-road-limit 12.25] [--steps 3000]

하는 일:
  - 시뮬레이터 대신 가짜 DrivingController를 넣고 control_driving을 수천 번 호출합니다.
  - 정상 주행, 급커브, 장애물 여러 개, 역주행, 충돌, 정지, 상대 차량 등
    경계 상황 입력을 넣어 예외(크래시)가 나는지 봅니다.
  - 출력값 범위(steering/throttle -1~1, brake 0~1), NaN, 호출당 시간을 확인합니다.

이 테스트는 '죽지 않는 코드'인지만 봅니다. 랩타임·완주 여부는 시뮬레이터에서 확인하세요.
종료 코드: 0 = 통과, 1 = 실패
"""
import argparse
import importlib.util
import math
import os
import random
import sys
import time
import types


class FakeCarControls(object):
    def __init__(self):
        self.steering = 0.0
        self.throttle = 0.0
        self.brake = 0.0


class FakeSensingInfo(object):
    pass


def install_fake_interface(half_road_limit):
    """DrivingInterface.drive_controller 를 가짜로 등록 (airsim·win32 불필요)."""
    pkg = types.ModuleType("DrivingInterface")
    pkg.__path__ = []
    mod = types.ModuleType("DrivingInterface.drive_controller")

    class DrivingController(object):
        def set_enable_api_control(self, flag):
            self._api = flag

        def __init__(self):
            self.half_road_limit = half_road_limit

    mod.DrivingController = DrivingController
    pkg.drive_controller = mod
    sys.modules["DrivingInterface"] = pkg
    sys.modules["DrivingInterface.drive_controller"] = mod


def load_client(path):
    spec = importlib.util.spec_from_file_location("my_car_under_test", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)  # __main__ 블록은 실행되지 않음
    return module.DrivingClient()


def curve(kind, rng):
    """track_forward_angles 20개 생성"""
    if kind == "straight":
        return [0] * 20
    if kind == "gentle":
        s = rng.choice([-1, 1])
        return [s * i * 2 for i in range(20)]
    if kind == "sharp":   # 직각·헤어핀
        s = rng.choice([-1, 1])
        k = rng.randint(0, 10)
        return [0] * k + [s * min(180, (i + 1) * 30) for i in range(20 - k)]
    if kind == "s_curve":
        return [int(60 * math.sin(i / 3.0)) for i in range(20)]
    return [rng.randint(-180, 180) for _ in range(20)]


def make_info(rng, hrl, scenario):
    si = FakeSensingInfo()
    road = hrl - 1.25
    si.to_middle = rng.uniform(-road, road)
    si.collided = False
    si.speed = rng.uniform(0, 200)
    si.moving_forward = True
    si.moving_angle = rng.uniform(-30, 30)
    si.lap_progress = rng.uniform(0, 100)
    si.track_forward_angles = curve(rng.choice(["straight", "gentle", "sharp", "s_curve", "random"]), rng)
    n_obs = rng.choice([0, 0, 1, 2, 3, 5])
    obs, d = [], rng.uniform(0, 30)
    for _ in range(n_obs):
        obs.append({"dist": round(d, 2), "to_middle": round(rng.uniform(-road, road), 2)})
        d += rng.uniform(1, 40)
    si.track_forward_obstacles = [o for o in obs if o["dist"] <= 200]
    si.opponent_cars_info = []
    si.distance_to_way_points = [round(2 + i * 10 + rng.uniform(-1, 1), 2) for i in range(20)]

    # 경계 상황
    if scenario == "stopped":
        si.speed = 0.0
    elif scenario == "reverse":
        si.speed = -rng.uniform(0, 20)
        si.moving_forward = False
        si.moving_angle = rng.choice([-1, 1]) * rng.uniform(90, 180)
    elif scenario == "collided":
        si.collided = True
        si.speed = rng.uniform(0, 5)
        si.track_forward_obstacles = [{"dist": 0.5, "to_middle": si.to_middle}]
    elif scenario == "offroad":
        si.to_middle = rng.choice([-1, 1]) * rng.uniform(hrl, hrl + 8)
        si.moving_angle = rng.uniform(-90, 90)
    elif scenario == "opponents":
        si.opponent_cars_info = [{"car_name": "Car2", "dist": round(rng.uniform(-200, 200), 2),
                                  "to_middle": round(rng.uniform(-road, road), 2),
                                  "speed": round(rng.uniform(0, 180), 2)}]
    elif scenario == "obstacle_ahead":
        si.track_forward_obstacles = [{"dist": round(rng.uniform(0, 15), 2),
                                       "to_middle": round(si.to_middle + rng.uniform(-1, 1), 2)}]
    elif scenario == "max_speed":
        si.speed = rng.uniform(200, 260)
    return si


SCENARIOS = ["normal", "normal", "normal", "stopped", "reverse", "collided",
             "offroad", "opponents", "obstacle_ahead", "max_speed"]


def bad_number(x, lo, hi):
    try:
        v = float(x)
    except (TypeError, ValueError):
        return "숫자가 아님({!r})".format(x)
    if math.isnan(v) or math.isinf(v):
        return "NaN/inf"
    if v < lo - 1e-9 or v > hi + 1e-9:
        return "범위 밖({:.3f}, 허용 {}~{})".format(v, lo, hi)
    return None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("path")
    ap.add_argument("--half-road-limit", type=float, default=12.25,
                    help="싸피맵 도로폭 22m 기준 11 + 1.25 = 12.25")
    ap.add_argument("--steps", type=int, default=3000)
    ap.add_argument("--seed", type=int, default=0)
    args = ap.parse_args()

    install_fake_interface(args.half_road_limit)
    sys.path.insert(0, os.path.dirname(os.path.abspath(args.path)))
    try:
        client = load_client(args.path)
    except Exception as e:
        print("[실패] DrivingClient 생성 중 예외: {!r}".format(e))
        return 1
    if getattr(client, "is_debug", False):
        print("[경고] is_debug = True (print가 많으면 주기가 밀릴 수 있음)")

    rng = random.Random(args.seed)
    crashes, range_issues, times = {}, {}, []
    for step in range(args.steps):
        scenario = SCENARIOS[step % len(SCENARIOS)]
        si = make_info(rng, args.half_road_limit, scenario)
        cc = FakeCarControls()
        t0 = time.perf_counter()
        try:
            out = client.control_driving(cc, si)
        except Exception as e:
            key = "{}: {!r}".format(scenario, e)
            crashes.setdefault(key, step)
            continue
        times.append(time.perf_counter() - t0)
        if out is None:
            crashes.setdefault("{}: control_driving이 None을 반환".format(scenario), step)
            continue
        for name, lo, hi in (("steering", -1, 1), ("throttle", -1, 1), ("brake", 0, 1)):
            msg = bad_number(getattr(out, name, None), lo, hi)
            if msg:
                range_issues.setdefault("{} {} ({})".format(name, msg, scenario), step)

    ok = True
    if crashes:
        ok = False
        print("[실패] 예외 발생 {}종 (서버에서 '실행 실패'가 날 수 있음):".format(len(crashes)))
        for k, s in list(crashes.items())[:15]:
            print("   step {:>5}  {}".format(s, k))
    if range_issues:
        print("[경고] 출력값 이상 {}종 (시뮬레이터가 잘라 쓸 수도 있지만 의도 확인):".format(len(range_issues)))
        for k, s in list(range_issues.items())[:15]:
            print("   step {:>5}  {}".format(s, k))
    if times:
        times.sort()
        p99 = times[int(len(times) * 0.99) - 1] * 1000
        mx = times[-1] * 1000
        print("호출 시간: p99 {:.2f} ms, 최대 {:.2f} ms (제어 주기 100 ms)".format(p99, mx))
        if p99 > 20:
            ok = False
            print("[실패] 호출이 너무 느립니다. 제어 주기 안에 끝나야 합니다.")
    print("결과: {}".format("통과" if ok else "실패"))
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
