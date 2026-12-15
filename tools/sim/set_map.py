"""시뮬레이터 맵 바꾸기 (Windows). settings/ 의 맵 파일을 두 곳에 복사한다.

    python tools/sim/set_map.py 61        # 정규 리그 맵
    python tools/sim/set_map.py 71        # 같은 트랙 저사양판 (느린 PC)

복사 위치
  1) <시뮬레이터>/Algo/Binaries/Win64/settings.json : 시뮬레이터가 실제로 읽는 곳.
     '문서' 경로에 한글이 있으면 시뮬레이터가 문서 폴더 설정을 기본값으로 덮어써서 여기에 둔다.
  2) <문서>/AirSim/settings.json : 봇(drive_controller.py)이 차 이름을 읽는 곳.
시뮬레이터를 다시 띄워야 적용된다 (race_run.py는 매번 새로 띄움).
"""
import argparse
import ctypes
import glob
import os
import shutil

REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))


def documents_dir():
    buf = ctypes.create_unicode_buffer(260)
    ctypes.windll.shell32.SHGetFolderPathW(None, 5, None, 0, buf)   # CSIDL_PERSONAL
    return buf.value


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("map", choices=["61", "71"])
    ap.add_argument("--sim-dir", default=os.environ.get("SSAFY_SIM_DIR",
                                                        os.path.join(os.path.dirname(REPO), "Simulator")))
    args = ap.parse_args()
    src = sorted(glob.glob(os.path.join(REPO, "settings", "map%s_타임어택*.json" % args.map)))
    if not src:
        raise SystemExit("settings/ 에 map%s 타임어택 파일이 없음" % args.map)
    targets = [os.path.join(args.sim_dir, "Algo", "Binaries", "Win64", "settings.json"),
               os.path.join(documents_dir(), "AirSim", "settings.json")]
    for t in targets:
        os.makedirs(os.path.dirname(t), exist_ok=True)
        shutil.copyfile(src[0], t)
        print("복사:", os.path.basename(src[0]), "->", t)


if __name__ == "__main__":
    main()
