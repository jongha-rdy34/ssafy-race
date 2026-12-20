"""주행 로그로 봇의 차선 선택(choose_lane)만 다시 계산해 보기 (테스트 도구. 시뮬레이터 불필요)

1220_205sec 계열 봇(choose_lane(blockers, to_middle, base_line, lane_limit, angles)이 있는 봇)용.
상수를 바꿨을 때 문제 구간에서 목표 차선이 어떻게 달라지는지, 주행(5분) 전에 확인한다.

사용 (저장소 루트에서, airsim 패키지가 설치된 Python 3.7로):
    python tools/sim/lane_replay.py <module> <label> <p_from> <p_to> [<처음 목표 차선>] [상수=값 ...]
예:
    python tools/sim/lane_replay.py submission.claude.my_car claude-46-nolimiter 64.0 64.9 2.2
    python tools/sim/lane_replay.py submission.claude.my_car claude-50-outside-pass 94.2 94.6 -5.8 INSIDE_TURN_DEG=50

출력: 구간 안 틱마다 (진행률, 차 위치, 앞 장애물, 다시 계산한 목표 차선, 로그에 남은 목표 차선)
주의: 로그의 track_forward_angles는 앞 8개만 남아 있어 실제(20개)와 조금 다를 수 있다.
      base_line(코너 라인)은 0으로 두므로 장애물 회피 판단만 본다.
"""
import importlib
import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(HERE))
BOT_ROOT = os.path.join(REPO, "bot_python")
sys.path.insert(0, BOT_ROOT)
sys.path.insert(0, os.path.join(BOT_ROOT, "DrivingInterface"))

import DrivingInterface.drive_controller as dc  # noqa: E402

dc.DrivingController.__init__ = lambda self, *a, **k: None   # 시뮬레이터에 접속하지 않게


def main():
    if len(sys.argv) < 5:
        print(__doc__)
        return 1
    module, label, lo, hi = sys.argv[1], sys.argv[2], float(sys.argv[3]), float(sys.argv[4])
    rest = sys.argv[5:]
    prev = 0.0
    if rest and "=" not in rest[0]:
        prev = float(rest.pop(0))
    mod = importlib.import_module(module)
    cls = [v for v in vars(mod).values() if isinstance(v, type) and hasattr(v, "choose_lane")][0]
    bot = cls()
    bot.half_road_limit = 12.25
    for kv in rest:
        k, v = kv.split("=", 1)
        setattr(bot, k, float(v))
    bot.commit_m, bot.commit_side, bot.prev_target = None, 0, prev
    lane_limit = max(0.5, bot.half_road_limit - getattr(bot, "EDGE_MARGIN", 2.25))
    path = os.path.join(REPO, "runs", label, "tick.jsonl")
    for line in open(path, encoding="utf-8"):
        if not line.strip():
            continue
        t = json.loads(line)
        if not (lo <= t["p"] <= hi):
            continue
        bot.cur_speed = t["v"]
        blockers = [(o[0], o[1], 1.0) for o in t.get("obs", []) if o[0] > 0]
        target, _ = bot.choose_lane(blockers, t["m"], 0.0, lane_limit, t.get("ang", []))
        bot.prev_target = target
        print("%6.2f  m %5.1f  obs %-32s -> target %5.1f  (log %5.1f)" % (
            t["p"], t["m"], [(round(o[0]), round(o[1], 1)) for o in t.get("obs", [])[:2]], target, t.get("tg", 0)))
    return 0


if __name__ == "__main__":
    sys.exit(main())
