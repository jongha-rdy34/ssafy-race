"""테스트 전용: 봇 클래스를 감싸 매 틱 입력/출력을 jsonl로 기록한다. 제출물 아님.
race_run.py가 bot_python 폴더를 작업 폴더로 해서 실행한다.

    python logwrap.py <module> <jsonl 경로>

한 줄 = 한 틱. 키: p 진행률, v 속도, m to_middle, a moving_angle, c 충돌, fw moving_forward,
ang 전방 각도 8개, obs 전방 장애물 4개 [dist, to_middle], st/th/br 출력,
tg 봇의 self.prev_target, rv 봇의 self.reverse_count (봇에 없으면 기본값)
"""
import importlib
import json
import os
import sys

sys.path.insert(0, os.getcwd())
mod = importlib.import_module(sys.argv[1])
logf = open(sys.argv[2], "w", encoding="utf-8")


class Logged(mod.DrivingClient):
    def control_driving(self, car_controls, s):
        r = super().control_driving(car_controls, s)
        obs = [(round(o["dist"], 1), round(o["to_middle"], 2)) for o in (s.track_forward_obstacles or [])[:4]]
        logf.write(json.dumps({
            "p": round(s.lap_progress, 2), "v": round(s.speed, 1), "m": round(s.to_middle, 2),
            "a": round(s.moving_angle, 1), "c": int(bool(s.collided)), "fw": int(bool(s.moving_forward)),
            "ang": [round(x, 1) for x in (s.track_forward_angles or [])[:8]], "obs": obs,
            "st": round(r.steering, 3), "th": round(r.throttle, 2), "br": round(r.brake, 2),
            "tg": round(getattr(self, "prev_target", 0.0), 2), "rv": getattr(self, "reverse_count", 0),
        }) + "\n")
        return r


client = Logged()
client.run()
logf.close()
