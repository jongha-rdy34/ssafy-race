"""시뮬레이터 1회 주행 측정 (Windows 전용, 테스트 도구. 제출물 아님)

하는 일: 시뮬레이터를 새로 띄움 -> 봇 실행 -> 진행률/충돌/랩타임 측정 -> 시뮬레이터 종료.
봇은 logwrap.py로 감싸 매 틱 입력·출력을 jsonl로 남긴다(봇 코드는 그대로).

사용 (저장소 루트에서, airsim 의존성이 설치된 Python 3.7로):
    python tools/sim/race_run.py --module submission.claude.my_car --label claude-01
    python tools/sim/race_run.py --module submission.codex.my_car  --label codex-01 --map 71

  --module  bot_python 기준 모듈 경로 (예: submission.claude.my_car)
  --label   결과 파일 이름 (runs/<label>/ 에 저장)
  --map     61 또는 71. 지정하면 settings.json을 그 맵으로 바꾼 뒤 실행 (생략하면 현재 설정 그대로)
  --cutoff  출발 후 N초가 지나도 완주 못 하면 중단 (예: 기준 기록 + 15초). 결과는 "cutoff (N s)"
  --sim-dir 시뮬레이터 폴더 (기본: 환경변수 SSAFY_SIM_DIR, 없으면 저장소 옆의 ../Simulator)

결과: 마지막 줄 "RESULT {json}" 과 runs/<label>/result.json, tick.jsonl, bot.log
  result: complete / stuck (no progress 70s) / bot exited / timeout / cutoff
  분석: python tools/sim/analyze.py <label> [<비교할 label>]
  lap_time_s: 첫 움직임 ~ 완주까지 벽시계 시간(약 ±1초). 시뮬레이터 화면의 공식 기록과 다를 수 있음.

주의
  - 시뮬레이터는 PC에 하나만 뜬다. tools/sim/.sim.lock 으로 다른 에이전트와 겹치지 않게 기다린다.
  - 측정용으로 시뮬레이터 API(진행률·충돌)를 따로 읽는다. 이 값들을 봇 코드에 넣거나 하드코딩하면 실격.
"""
import argparse
import json
import os
import socket
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(HERE))
BOT_ROOT = os.path.join(REPO, "bot_python")
LOCK = os.path.join(HERE, ".sim.lock")
MAX_SEC = 420
NO_PROGRESS_SEC = 70
ROAD_HALF_SSAFY = 11.0   # 싸피맵(61/71) 도로 절반 폭. 맵이 제대로 떴는지 확인용

sys.path.insert(0, os.path.join(BOT_ROOT, "DrivingInterface"))
import airsim  # noqa: E402  (bot_python/DrivingInterface/airsim, msgpack-rpc-python 필요)


def kill_sim():
    for exe in ("Algo-Win64-Shipping.exe", "Algo.exe"):
        subprocess.call("taskkill /IM %s /F /T" % exe, shell=True,
                        stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    time.sleep(3)


def port_open():
    s = socket.socket()
    s.settimeout(1)
    try:
        s.connect(("127.0.0.1", 41451))
        return True
    except OSError:
        return False
    finally:
        s.close()


def acquire_lock(label):
    waited = 0
    while True:
        try:
            fd = os.open(LOCK, os.O_CREAT | os.O_EXCL | os.O_WRONLY)
            os.write(fd, ("%s %d %s" % (label, os.getpid(), time.ctime())).encode("utf-8"))
            os.close(fd)
            return
        except FileExistsError:
            # 30분 넘은 잠금은 비정상 종료로 보고 지운다
            if time.time() - os.path.getmtime(LOCK) > 1800:
                os.remove(LOCK)
                continue
            if waited % 60 == 0:
                print("시뮬레이터 사용 중 (%s). 기다리는 중..." % open(LOCK, encoding="utf-8").read(), flush=True)
            time.sleep(5)
            waited += 5


def connect():
    for _ in range(25):
        try:
            if not port_open():
                raise OSError("port closed")
            c = airsim.CarClient()
            u = c.getAlgoUserAPI('')
            return c, u
        except Exception:
            time.sleep(4)
    return None, None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--module", required=True)
    ap.add_argument("--label", required=True)
    ap.add_argument("--map", choices=["61", "71"])
    ap.add_argument("--cutoff", type=float, default=0,
                    help="출발 후 이 초가 지나도 완주 못 하면 중단 (개발 중 느린 버전을 빨리 버릴 때. 3회 검증 때는 쓰지 말 것)")
    ap.add_argument("--sim-dir", default=os.environ.get("SSAFY_SIM_DIR",
                                                        os.path.join(os.path.dirname(REPO), "Simulator")))
    args = ap.parse_args()

    out = os.path.join(REPO, "runs", args.label)
    os.makedirs(out, exist_ok=True)
    info = {"label": args.label, "module": args.module}

    acquire_lock(args.label)
    try:
        if args.map:
            subprocess.check_call([sys.executable, os.path.join(HERE, "set_map.py"), args.map,
                                   "--sim-dir", args.sim_dir])
        kill_sim()
        subprocess.Popen(["cmd", "/c", os.path.join(args.sim_dir, "run.bat")], cwd=args.sim_dir)
        for _ in range(90):
            if port_open():
                break
            time.sleep(1)
        time.sleep(12)
        c, u = connect()
        if u is None:
            info["error"] = "simulator API not reachable"
            print("RESULT " + json.dumps(info, ensure_ascii=False))
            return 1
        time.sleep(5)
        u = c.getAlgoUserAPI('')
        info.update({"road_half": u.ac_road_width_half, "max_lap": u.ac_max_lap})
        if u.ac_road_width_half != ROAD_HALF_SSAFY:
            info["error"] = "싸피맵이 아님 (settings.json 확인, --map 61 또는 71)"
            print("RESULT " + json.dumps(info, ensure_ascii=False))
            return 1

        log = open(os.path.join(out, "bot.log"), "w", encoding="utf-8")
        env = dict(os.environ, PYTHONIOENCODING="utf-8")
        bot = subprocess.Popen([sys.executable, "-u", os.path.join(HERE, "logwrap.py"), args.module,
                                os.path.join(out, "tick.jsonl")],
                               cwd=BOT_ROOT, stdout=log, stderr=subprocess.STDOUT, env=env)

        t0 = time.time()
        tstart = None
        last_print = 0
        collisions = []
        lastcol = None
        best_prog = 0.0
        best_t = time.time()
        sim_t0 = sim_t1 = None
        result = "timeout"
        while time.time() - t0 < MAX_SEC:
            try:
                s = c.getCarState('')
                u = c.getAlgoUserAPI('')
                col = c.simGetCollisionInfo('')
            except Exception as e:
                result = "api error: %s" % e
                break
            v = s.speed * 3.6
            prog = u.ac_player_lap_progress
            if tstart is None and v > 1:
                tstart = time.time()
                sim_t0 = s.timestamp
            if col.has_collided and col.time_stamp != lastcol:
                lastcol = col.time_stamp
                if not collisions or collisions[-1][1] != col.object_name:
                    collisions.append((round(prog, 1), col.object_name))
            if prog > best_prog + 0.2:
                best_prog = prog
                best_t = time.time()
            if time.time() - last_print > 20:
                last_print = time.time()
                print("  t=%3ds prog %5.1f%% v %5.1f" % (time.time() - t0, prog, v), flush=True)
            if u.ac_RaceComplete_YN:
                result = "complete"
                sim_t1 = s.timestamp
                break
            if bot.poll() is not None:
                result = "bot exited (code %s)" % bot.returncode
                break
            if tstart and args.cutoff and time.time() - tstart > args.cutoff:
                result = "cutoff (%ds)" % args.cutoff
                break
            if tstart and time.time() - best_t > NO_PROGRESS_SEC:
                result = "stuck (no progress %ds)" % NO_PROGRESS_SEC
                break
            time.sleep(1.0)   # 너무 자주 물으면 시뮬레이터가 느려진다

        try:
            # 시뮬레이터 타임스탬프 기준 랩타임. 12/20 측정에서는 벽시계 lap_time_s와 같게 나왔다
            info["sim_lap_s"] = round((sim_t1 - sim_t0) / 1e9, 1)
        except Exception:
            pass
        info.update({"result": result, "progress": round(best_prog, 1),
                     "lap_time_s": round(time.time() - tstart, 1) if (tstart and result == "complete") else None,
                     "collision_events": collisions})
        time.sleep(2)
        if bot.poll() is None:
            bot.kill()
        log.close()
        txt = open(os.path.join(out, "bot.log"), encoding="utf-8", errors="replace").read()
        info["penalty_lines"] = txt.count("Penalty applied")
        info["bot_errors"] = [l for l in txt.splitlines() if "Error" in l or "Traceback" in l][:5]
        with open(os.path.join(out, "result.json"), "w", encoding="utf-8") as f:
            json.dump(info, f, ensure_ascii=False, indent=1)
        print("RESULT " + json.dumps(info, ensure_ascii=False))
        return 0
    finally:
        kill_sim()
        if os.path.exists(LOCK):
            os.remove(LOCK)


if __name__ == "__main__":
    sys.exit(main())
