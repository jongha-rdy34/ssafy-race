"""싸피레이스 my_car.py 제출 전 정적 검사 (Python 3.7+, 표준 라이브러리만 사용)

사용법:
    python check_submission.py my_car.py

공지된 규칙(상세가이드, OT 자료) 중 코드만 보고 확인할 수 있는 항목을 검사합니다.
통과해도 '주행이 잘 된다'는 뜻은 아닙니다. 로컬 주행 검증은 따로 해야 합니다.
종료 코드: 0 = 오류 없음, 1 = 오류 있음 (경고는 종료 코드에 영향 없음)
"""
import ast
import io
import py_compile
import sys

# 부모 클래스(DrivingController)가 가진 메서드: override 금지 (허용 3개 제외)
PARENT_METHODS = {
    "set_enable_api_control", "__init__", "run", "set_gear", "game_playing",
    "getPlayerName", "getMapNum", "getControlMode", "get_current_milli_time",
    "initialize_client", "load_track_info", "getJosnfile", "getStartPos",
    "get_opponent_cars", "freeze_reset", "control_driving", "set_player_name",
}
ALLOWED_OVERRIDES = {"__init__", "control_driving", "set_player_name"}

# 부모 클래스 멤버 변수: half_road_limit 외 접근 금지
PARENT_ATTRS = {
    "all_obstacles", "backed_state", "client", "control_interval",
    "freeze_time_stamp", "map_num", "obstacle_points", "opponent_cars",
    "player_name", "way_points",
}

# drive_controller 모듈의 전역 설정값/내부 클래스: 직접 손대면 '변칙 주행'으로 볼 수 있음
PARENT_MODULE_NAMES = {
    "current_clock_speed", "no_control_interval_limit", "way_point_unit",
    "forward_angles_cnt", "distance_way_points_cnt", "forward_obstacle_cnt",
    "opponent_cars_cnt", "DrivingUtil", "CarState", "NoControlError",
}

# 서버에 없을 수 있는 import (기본 패키지 외는 게시판 요청 필요)
SAFE_IMPORTS = {
    "math", "random", "collections", "itertools", "functools", "heapq",
    "bisect", "copy", "enum", "typing", "dataclasses", "statistics",
    "DrivingInterface", "numpy",
}

errors, warnings = [], []


def err(line, msg):
    errors.append("[오류] {}줄: {}".format(line, msg))


def warn(line, msg):
    warnings.append("[경고] {}줄: {}".format(line, msg))


def main(path):
    # 1) 문법 검사
    try:
        py_compile.compile(path, doraise=True)
    except py_compile.PyCompileError as e:
        print("[오류] 문법 오류로 실행 불가:\n{}".format(e.msg))
        return 1

    with io.open(path, encoding="utf-8") as f:
        src = f.read()
    tree = ast.parse(src)

    # 2) DrivingClient 클래스 구조
    classes = {n.name: n for n in tree.body if isinstance(n, ast.ClassDef)}
    client = classes.get("DrivingClient")
    if client is None:
        err(1, "DrivingClient 클래스가 없습니다.")
    else:
        bases = [getattr(b, "id", getattr(b, "attr", "")) for b in client.bases]
        if "DrivingController" not in bases:
            err(client.lineno, "DrivingClient가 DrivingController를 상속하지 않습니다.")
        methods = {f.name: f for f in client.body
                   if isinstance(f, (ast.FunctionDef, ast.AsyncFunctionDef))}
        for name, fn in methods.items():
            if name in PARENT_METHODS and name not in ALLOWED_OVERRIDES:
                err(fn.lineno, "부모 메서드 '{}' override 금지".format(name))
        for need in ("__init__", "control_driving"):
            if need not in methods:
                err(client.lineno, "필수 메서드 '{}'가 없습니다.".format(need))
        init = methods.get("__init__")
        if init is not None:
            check_init(init)
        cd = methods.get("control_driving")
        if cd is not None:
            rets = [n for n in ast.walk(cd) if isinstance(n, ast.Return)]
            if not rets:
                err(cd.lineno, "control_driving이 car_controls를 return하지 않습니다.")

    # 3) 부모 변수/모듈 전역 접근, 위험한 호출
    for node in ast.walk(tree):
        if isinstance(node, ast.Attribute):
            if isinstance(node.value, ast.Name) and node.value.id == "self" \
                    and node.attr in PARENT_ATTRS:
                err(node.lineno, "부모 변수 self.{} 접근 금지 (half_road_limit만 허용)".format(node.attr))
            elif node.attr in ("way_points", "all_obstacles", "obstacle_points"):
                err(node.lineno, "'{}' 접근은 규칙 위반으로 볼 수 있습니다.".format(node.attr))
            if node.attr in ("sleep",):
                warn(node.lineno, "sleep 호출: 명령 주기를 바꾸는 변칙 주행으로 볼 수 있음")
        if isinstance(node, ast.Name) and node.id in PARENT_MODULE_NAMES:
            err(node.lineno, "drive_controller 내부 이름 '{}' 사용 금지".format(node.id))
        if isinstance(node, ast.Global):
            for n in node.names:
                if n in PARENT_MODULE_NAMES or n == "enable_api_control":
                    err(node.lineno, "부모 모듈 전역변수 '{}' 변경 금지".format(n))
        if isinstance(node, ast.Call) and isinstance(node.func, ast.Name):
            if node.func.id in ("open", "exec", "eval", "__import__"):
                warn(node.lineno, "{}() 호출: 서버에서 실패하거나 규칙 위반 소지".format(node.func.id))
        if isinstance(node, (ast.Import, ast.ImportFrom)):
            mods = [a.name for a in node.names] if isinstance(node, ast.Import) \
                else [node.module or ""]
            for m in mods:
                root = m.split(".")[0]
                if root in ("threading", "multiprocessing", "subprocess", "os", "time"):
                    warn(node.lineno, "'{}' import: 주기 변경·외부 접근 소지, 꼭 필요한지 확인".format(m))
                elif root not in SAFE_IMPORTS:
                    warn(node.lineno, "'{}' import: 서버 설치 여부 확인 필요(게시판 요청)".format(m))

    # 4) 디버그 출력
    n_print = sum(1 for n in ast.walk(tree)
                  if isinstance(n, ast.Call) and getattr(n.func, "id", "") == "print")
    if n_print > 25:
        warn(1, "print 호출이 {}개입니다. 제출본에서는 is_debug로 꺼 두세요.".format(n_print))

    # 5) main 블록
    if "client.run()" not in src or "DrivingClient()" not in src:
        err(1, "if __name__ == '__main__' 블록(DrivingClient(), client.run())이 템플릿과 다릅니다.")

    for m in errors + warnings:
        print(m)
    print("\n결과: 오류 {}개, 경고 {}개".format(len(errors), len(warnings)))
    return 1 if errors else 0


def is_const(node, value):
    """Python 3.7(NameConstant)과 3.8+(Constant) 모두에서 True/False 상수 판별"""
    return type(node).__name__ in ("Constant", "NameConstant") and node.value is value


def check_init(init):
    """생성자: is_debug=False, api control 설정, super().__init__()이 마지막."""
    for node in ast.walk(init):
        if isinstance(node, ast.Assign):
            for t in node.targets:
                if isinstance(t, ast.Attribute) and t.attr == "is_debug":
                    v = node.value
                    if is_const(v, True):
                        err(node.lineno, "self.is_debug = True 입니다. 제출 전 False로.")
                if isinstance(t, ast.Attribute) and t.attr == "enable_api_control":
                    v = node.value
                    if is_const(v, False):
                        err(node.lineno, "enable_api_control = False(키보드 모드) 입니다.")
    calls = [n for n in init.body if isinstance(n, ast.Expr) and isinstance(n.value, ast.Call)]
    names = [getattr(c.value.func, "attr", "") for c in calls]
    if "set_enable_api_control" not in names:
        err(init.lineno, "super().set_enable_api_control(...) 호출이 없습니다.")
    if not names or names[-1] != "__init__":
        err(init.lineno, "생성자 마지막 줄이 super().__init__()이어야 합니다.")


if __name__ == "__main__":
    if len(sys.argv) != 2:
        print(__doc__)
        sys.exit(2)
    sys.exit(main(sys.argv[1]))
