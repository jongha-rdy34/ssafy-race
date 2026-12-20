# 싸피레이스 주행 봇 – 에이전트 작업 규칙

코딩 에이전트는 작업 전에 이 파일과 `README.md`(폴더 지도)를 먼저 읽는다.

## 프로젝트
- SSAFY 싸피레이스: MS AirSim 기반 시뮬레이터에서 자율주행 봇 랩타임을 겨루는 대회.
- 정규 리그: 타임어택-싸피 (Map 61, 장애물 있음, 도로폭 22m, 길이 5,910m). 마감 2026-12-27 23:59:59.
- 서버는 `my_car.py` 한 파일만 받아 서버의 `drive_controller.py`와 합쳐 실행한다.
- `control_driving(car_controls, sensing_info)`가 0.1초마다 호출된다.

## 절대 규칙 (위반 시 실격)
1. 수정은 `my_car.py`만 (아래 '작업 방식'의 지정 파일). 그 안에서도 import 구문, `__init__`의 편집 영역, `control_driving` 내부만 고친다.
   custom 함수/클래스는 `my_car.py` 안에 추가해도 된다.
2. 부모 클래스 변수는 `self.half_road_limit`만 쓴다. `self.way_points`, `self.all_obstacles`,
   `self.obstacle_points`, `self.client`, `self.opponent_cars` 등은 읽지도 말고, 그 값을 하드코딩하지도 않는다.
3. `run` 등 부모 메서드를 override하지 않는다. `time.sleep`, 스레드 등으로 제어 주기를 바꾸지 않는다.
4. `DrivingInterface/` 폴더와 `if __name__ == '__main__':` 블록은 건드리지 않는다.
5. 표준 라이브러리 + numpy 외 패키지를 import하지 않는다.
6. 제출본은 `self.is_debug = False`, `self.enable_api_control = True`.

## 입력 (sensing_info)
| 이름 | 뜻 |
| --- | --- |
| to_middle | 도로 중앙선에서 차까지 거리(m). + 오른쪽, - 왼쪽 |
| collided | 충돌 중이면 True |
| speed | 속도 km/h |
| moving_forward | 정주행 True, 역주행 False |
| moving_angle | 도로 방향 대비 진행 각도(도). + 오른쪽, - 왼쪽 |
| track_forward_angles | 전방 10m 간격 20개 지점의 도로 방향 각도 리스트. + 오른쪽으로 굽음 |
| track_forward_obstacles | 전방 200m 장애물 [{'dist', 'to_middle'}], 가까운 순. 장애물 폭 2m(to_middle ±1m) |
| opponent_cars_info | 앞뒤 200m 상대 차 [{'car_name','dist','to_middle','speed'}], dist 전방 +, 후방 - |
| distance_to_way_points | 전방 20개 way-point까지 직선거리 |
| lap_progress | 진행률 %, 100이면 완주 |
| self.half_road_limit | 도로 절반 폭 + 차 절반 폭(1.25m). 싸피맵 약 12.25 |

## 출력 (car_controls)
- steering: -1(왼쪽) ~ +1(오른쪽)
- throttle: -1(후진) ~ +1(전진)
- brake: 0 ~ 1
- 범위를 벗어나지 않도록 마지막에 clamp한다.

## 서버/시뮬레이터 동작 (drive_controller.py에서 확인한 사실)
- 차가 도로 밖(|to_middle| > half_road_limit)이고 속도 40km/h 초과면 brake 0.9 페널티가 강제된다.
- 속도 1km/h 이하로 30초(300틱) 멈춰 있으면 주행이 종료된다.
- control_driving이 예외를 던지면 봇이 죽는다. 빈 리스트 인덱싱, 0으로 나누기에 특히 주의.

## 작업 방식
- 한 번에 한 가지 기능만 바꾼다(예: 코너 감속, 장애물 회피, 충돌 복구).
- 상수(튜닝값)는 `__init__`에 이름 붙여 모아 둔다.
- **수정 대상은 사용자가 지정한 파일 하나뿐이다.** 지정이 없으면 먼저 묻는다.
  - 탐색 단계: 담당자의 `bot_python/<이니셜>ver/my_car.py` (KJHver, LJAver, SJMver)
  - 통합·고도화 단계: `bot_python/my_car.py` (통합본 = 정규 리그 제출본)
  - 고도화 단계(12/21~): 작업자별 `bot_python/submission/<폴더>/my_car.py` (KJH: claude·codex, LJA, SJM). 기준 봇·규칙·작업 루프·최고 기록 검증 순서는 `bot_python/submission/README.md`
  - 시뮬레이터 주행·측정은 `tools/sim/race_run.py`로 할 수 있다(Windows, 시뮬레이터가 있는 PC). 아래 "시뮬레이터는 ... 직접 돌릴 수 없다"는 그 도구가 없는 환경 기준
  - 다른 팀원의 버전 폴더는 참고용으로 읽기만 한다. 고치거나 내 폴더로 통째로 복사하지 않는다.
  - `bot_python/DrivingInterface/`, `templates/`, `docs/`, `downloads/`, `settings/`는 읽기 전용.
- 다른 버전의 로직을 가져올 때는 한 번에 한 부품(함수)만 옮기고, 어디서 가져왔는지 주석에 남긴다.
- 실행은 `bot_python`에서 `python -m <이니셜>ver.my_car` (통합본은 `python my_car.py`). 버전 폴더 안에서 직접 실행하면 `DrivingInterface`를 못 찾는다.
- 변경 후 반드시 아래 두 검사를 저장소 루트에서 수정한 파일 경로로 돌리고 결과를 보고에 붙인다.
  ```
  python verify/check_submission.py bot_python/<수정한 파일>
  python verify/smoke_test.py bot_python/<수정한 파일>
  ```
- 시뮬레이터는 Windows GUI라 에이전트가 직접 돌릴 수 없다. 사람이 돌린 로그와 `records/주행기록.md`를 보고 판단한다.
- 근거가 필요하면 `docs/text/`의 문서를 인용한다. 문서에 없는 동작은 추측이라고 밝힌다.

## 보고 형식
1. 수정한 파일 경로, 무엇을 왜 바꿨는지 (3줄 이내)
2. 바뀐 상수와 값
3. check_submission / smoke_test 결과
4. 사람이 시뮬레이터에서 확인해야 할 구간과 기대 동작
