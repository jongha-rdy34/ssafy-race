"""race_run.py 주행 로그 분석 (테스트 도구. 제출물 아님. 어느 Python 3.7+에서나)

사용 (저장소 루트에서):
    python tools/sim/analyze.py <label>                  요약: 결과, 멈춤·충돌 지점, 속도 기반 주행 시간
    python tools/sim/analyze.py <label> <base_label>     위 요약 + 기준 주행과 10% 구간별·1% 구간별 시간 비교
    python tools/sim/analyze.py <label> --zoom 64.0 65.0 그 진행률 구간의 틱을 출력 (충돌 원인 볼 때)

읽는 파일: runs/<label>/result.json, runs/<label>/tick.jsonl (키 설명은 logwrap.py 맨 위)

'속도 기반 주행 시간': 틱마다 (진행 거리 / 속도)를 더한 값, 멈춘 틱(1km/h 이하)은 0.1초.
  벽시계 랩타임과 보통 1~2초 안으로 맞는다. 렉이 심한 주행(예: 느린 PC의 Map 61)에서는 벽시계보다
  훨씬 작게 나오므로, 그 차이로 렉이 기록을 얼마나 늘렸는지 볼 수 있다.
트랙 길이는 진행률 1%당 59.1m(5,910m)로 계산한다.
"""
import json
import os
import sys

REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
M_PER_PCT = 59.1


def load(label):
    path = os.path.join(REPO, "runs", label, "tick.jsonl")
    ticks = []
    with open(path, encoding="utf-8") as f:
        for line in f:
            line = line.strip()
            if line:
                try:
                    ticks.append(json.loads(line))
                except ValueError:
                    pass
    start = next((i for i, t in enumerate(ticks) if t.get("v", 0) > 1), 0)
    return ticks[start:]


def step_times(T):
    """틱 i에 걸린 (시뮬레이터) 시간 추정 리스트."""
    out = [0.0]
    for i in range(1, len(T)):
        dp = (T[i]["p"] - T[i - 1]["p"]) * M_PER_PCT
        v = (abs(T[i]["v"]) + abs(T[i - 1]["v"])) / 2 / 3.6
        if dp > 0 and v > 1:
            out.append(dp / v)
        elif v <= 1:
            out.append(0.1)
        else:
            out.append(0.0)   # 진행률은 약 0.17% 단위로만 바뀐다. 거리는 다음 갱신 틱에서 센다
    return out


def summary(label):
    res_path = os.path.join(REPO, "runs", label, "result.json")
    if os.path.exists(res_path):
        r = json.load(open(res_path, encoding="utf-8"))
        print("result.json: %s, lap %s s, progress %s%%, penalty %s, collisions %s" % (
            r.get("result"), r.get("lap_time_s"), r.get("progress"), r.get("penalty_lines"),
            r.get("collision_events")))
    T = load(label)
    st = step_times(T)
    print("ticks %d, 마지막 진행률 %.1f%%, 최고 속도 %.0f km/h, 속도 기반 주행 시간 %.1f s" % (
        len(T), T[-1]["p"], max(t["v"] for t in T), sum(st)))
    slow, cur = [], None
    for i, t in enumerate(T):
        low = t["v"] < 25 and i > 100
        if low and cur is None:
            cur = [i, i]
        elif low:
            cur[1] = i
        elif cur:
            slow.append(cur)
            cur = None
    for a, b in slow:
        print("  25km/h 미만 %.1f s @ %.1f%%" % ((b - a) * 0.1, T[a]["p"]))
    hits = sorted(set(round(t["p"], 1) for i, t in enumerate(T) if t.get("c") and i and not T[i - 1].get("c")))
    print("  충돌 시작 지점(%%): %s" % hits)
    return T, st


def compare(A, sa, B, sb):
    def cum_at(T, st, p):
        tot = 0.0
        for t, s in zip(T, st):
            if t["p"] >= p:
                return tot
            tot += s
        return None
    print("\n10% 구간별 (속도 기반 누적 시간, 기준 -> 이번, 구간 차이)")
    pa = pb = 0.0
    for p in range(10, 101, 10):
        a, b = cum_at(A, sa, p), cum_at(B, sb, p)
        if a is None or b is None:
            break
        print("  %3d%%  %6.1f -> %6.1f   %+5.1f" % (p, a, b, (b - pb) - (a - pa)))
        pa, pb = a, b

    def bins(T, st):
        d = {}
        for t, s in zip(T, st):
            k = int(t["p"])
            d[k] = d.get(k, 0.0) + s
        return d
    ba, bb = bins(A, sa), bins(B, sb)
    diff = sorted((bb[k] - ba[k], k) for k in ba if k in bb and k < 100)
    print("1% 구간 중 이번이 가장 느린 곳:", [(k, round(x, 1)) for x, k in diff[::-1][:8]])
    print("1% 구간 중 이번이 가장 빠른 곳:", [(k, round(x, 1)) for x, k in diff[:8]])


def zoom(T, lo, hi):
    print("\n   p      v     tg      m      a     st  th   br  c  ang[0:7]  obs[0:3](dist,to_middle)")
    for t in T:
        if lo <= t["p"] <= hi:
            print("%6.2f %6.1f %6.1f %6.2f %6.1f %6.2f %3.1f %4.2f %d %s %s" % (
                t["p"], t["v"], t.get("tg", 0), t["m"], t["a"], t["st"], t["th"], t["br"], t.get("c", 0),
                [round(x) for x in t.get("ang", [])[:7]],
                [(round(o[0]), round(o[1], 1)) for o in t.get("obs", [])[:3]]))


def main():
    args = sys.argv[1:]
    if not args:
        print(__doc__)
        return 1
    z = None
    if "--zoom" in args:
        i = args.index("--zoom")
        z = (float(args[i + 1]), float(args[i + 2]))
        args = args[:i] + args[i + 3:]
    print("== %s" % args[0])
    T, st = summary(args[0])
    if len(args) > 1:
        print("\n== 기준 %s" % args[1])
        A, sa = summary(args[1])
        compare(A, sa, T, st)
    if z:
        zoom(T, *z)
    return 0


if __name__ == "__main__":
    sys.exit(main())
