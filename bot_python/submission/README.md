# 제출본 작업 기획서 (팀원별 에이전트)

팀원 각자가 자기 에이전트(Claude Code, Codex 등)에게 같은 기준 봇을 맡겨 개선한다.
영역을 나누지 않는다. 각 에이전트의 작업 방식과 세 세션의 서로 다른 시각에서 새로운 접근이 나오게 하는 것이 목적이다.
검증된 최고 기록만 보고하고, 그다음 서버에 낸다.

## 현재 기준 (최고 기록이 검증될 때마다 이 표를 갱신)
| 항목 | 값 |
| --- | --- |
| 기준 봇 | `bot_python/submission/claude/1220_205sec/my_car.py` (태그 `claude-submit-1220-2-205sec`) |
| 서버 기록 | 타임어택-싸피 **03:26.23 (206.2초)**, 배틀연습-싸피 03:28.65 (12/20 21:31 제출) |
| 로컬 기록 | Map 71 205.5초 (KJH 노트북). Map 61 3회 완주 |
| 지금까지 해 본 것 | `bot_python/submission/claude/실험정리_1220.md` (성공·실패한 시도와 이유, 남은 문제) |

## 폴더와 브랜치
| 작업자 | 폴더 (이 안의 파일만 수정) | 브랜치 | 실행 모듈 |
| --- | --- | --- | --- |
| KJH | `bot_python/submission/claude/`, `bot_python/submission/codex/` | `jongha_rdy/claude`, `codex/submit` | `submission.claude.my_car` 등 |
| LJA | `bot_python/submission/LJA/` | `LJA/submit` | `submission.LJA.my_car` |
| SJM | `bot_python/submission/SJM/` | `SJM/submit` | `submission.SJM.my_car` |

- 처음 시작할 때 기준 봇을 자기 폴더의 `my_car.py`로 복사하고, 빈 `기록.md`를 만든다.
- 폴더 안 구성: `my_car.py`(작업본, 그대로 업로드 가능), `기록.md`(주행 기록), `MMDD_NNNsec/`(최고 기록 백업)
- 파일 이름이 `my_car.py`라서 **그대로 서버에 업로드**할 수 있다. 다른 파일에 의존하면 안 된다.

## 규칙
`AGENTS.md`의 절대 규칙(위반 시 팀 실격)을 그대로 따른다. 특히:
1. 제출 파일 안에서도 import 구문, `__init__`의 편집 영역, `control_driving` 내부, custom 함수/클래스만 고친다.
   `if __name__ == '__main__':` 블록과 `set_player_name`은 그대로 둔다.
2. 부모 클래스 변수는 `self.half_road_limit`만. `way_points`, `all_obstacles`, `client` 등은 읽지도, 값을 하드코딩하지도 않는다.
3. `run` 등 부모 메서드 override 금지, `time.sleep`·스레드 금지, 표준 라이브러리 + numpy만.
4. 제출본은 `self.is_debug = False`, `self.enable_api_control = True`.

작업 규칙

5. **자기 폴더만 수정**한다. 다른 사람 폴더는 열어서 참고해도 되나 수정하지 않는다.
6. `README.md`, `AGENTS.md`, `tools/`, `verify/`, `DrivingInterface/`는 수정하지 않는다(읽기는 가능). `records/`는 서버 제출 기록만 추가한다.
7. 측정 도구가 주는 진행률·충돌 정보는 **분석용**이다. 그 값(장애물 위치, 코스 좌표, 충돌 지점의 진행률 등)을
   봇 코드에 하드코딩하면 규칙 2 위반이다. 봇은 실행 중 받은 `sensing_info`만으로 판단해야 한다.
8. 시뮬레이터는 PC에 하나만 뜬다. 직접 띄우지 말고 항상 `race_run.py`로 돌린다(잠금 파일로 순서를 기다린다).
9. 커밋은 자기 브랜치에만. `main` 직접 push 금지. main에는 PR로 합친다.

## 환경 (Windows, PC마다 처음 한 번)
- 시뮬레이터: 저장소 옆 폴더 `../Simulator` (다른 곳이면 환경변수 `SSAFY_SIM_DIR`에 경로 지정)
- Python **3.7** 가상환경 (3.10 이상은 msgpack-rpc-python이 쓰는 tornado 4가 동작하지 않음):
  ```
  py -3.7 -m venv <경로>\race-py37
  <경로>\race-py37\Scripts\python.exe -m pip install numpy msgpack-rpc-python pywin32
  ```
- 에이전트는 **저장소 루트에서** 실행한다(`CLAUDE.md`/`AGENTS.md`를 자동으로 읽음).
- 맵: 개발은 **Map 71**(같은 트랙·장애물의 저사양판). 느린 PC에서는 Map 61이 렉 때문에 벽시계 기록이 크게 늘어난다
  (KJH 노트북: 같은 코드 Map 71 205.5초, Map 61 242~260초). 지금까지 서버 기록은 로컬 Map 71 기록과 거의 같았다
  (216.4 → 220.8초, 205.5 → 206.2초).
- **PC가 다르면 기록이 다르다.** 새 PC에서는 먼저 기준 봇을 Map 71로 3회 돌려 그 PC의 기준 기록(3회 중 최악)을 잡는다.

## 작업 루프 (한 번에 한 가지)
1. 최근 주행 로그에서 시간을 가장 많이 잃는 곳 하나를 고른다(충돌·멈춤·과감속·저속 구간).
   ```
   python tools/sim/analyze.py <label> [<비교할 label>]        # 멈춤·충돌 지점, 구간별 시간 비교
   python tools/sim/analyze.py <label> --zoom 64.0 65.0         # 그 구간 틱별 입력·출력
   ```
   - `runs/<label>/result.json`: 결과, 충돌 지점(진행률, 물체 이름)
   - `runs/<label>/tick.jsonl`: 틱마다 입력·출력 (키 설명은 `tools/sim/logwrap.py` 맨 위)
2. 그 원인 하나만 고친다. 상수는 `__init__`에 이름 붙여 두고, 왜 바꿨는지(어느 주행 몇 %에서 무슨 일) 주석을 단다.
   차선 선택을 바꿨으면 주행 전에 `tools/sim/lane_replay.py`로 문제 구간을 다시 계산해 본다.
3. 정적 검사 2종 (저장소 루트):
   ```
   python verify/check_submission.py bot_python/submission/<폴더>/my_car.py   # 오류 0개
   python verify/smoke_test.py bot_python/submission/<폴더>/my_car.py         # 결과: 통과
   ```
4. 시뮬레이터 주행 (저장소 루트, Python 3.7로. 1회 약 5분):
   ```
   <race-py37>\Scripts\python.exe tools/sim/race_run.py --module submission.<폴더>.my_car --label <폴더>-<번호> --map 71 --cutoff <기준 기록+15>
   ```
   `--cutoff`: 기준 기록보다 한참 느린 버전은 끝까지 기다리지 않고 중단한다(205초 기준이면 220).
5. 좋아졌으면 남기고 커밋, 나빠졌으면 되돌린다. 랩타임은 같은 코드도 ±3초쯤 흔들리니 한 번 결과로 단정하지 않는다
   (`analyze.py`의 '속도 기반 주행 시간'과 충돌 지점을 같이 본다).
6. `기록.md`에 한 줄 추가한다.

## 최고 기록을 갱신했을 때 (순서를 지킨다)
1. **백업**: `<폴더>/MMDD_NNNsec/`에 `my_car.py`와 `change.md`(기록, 바꾼 것과 이유, 바뀐 상수, 검사 결과)를 만든다.
   같은 이름이 있으면 `_v2`를 붙인다. 커밋·push(자기 브랜치).
2. **3회 검증**: 같은 PC·같은 맵에서 연속 3회 (`--cutoff` 없이). **3/3 완주**이고 **3회 중 최악 기록**이 기준 기록보다
   짧아야 갱신으로 인정한다. 결과를 `change.md`와 `기록.md`에 적는다.
3. **보고**: 검증되면 사람에게 보고한다 (아래 보고 형식 + 3회 기록). 검증 전에는 "갱신"이라고 보고하지 않는다.
4. **서버 제출**(사람이 함): 보고를 받은 뒤 제출한다. 정규 리그는 **마지막 제출이 최종 순위**이고 리그별 하루 제출 횟수가 제한된다.
   제출하면 `records/제출기록.md`에 줄을 추가하고, 제출한 커밋에 `<폴더>-submit-MMDD-N-<NNN>sec` 태그를 단다
   (예: `claude-submit-1220-2-205sec`). 서버 기록이 기준보다 좋으면 위 '현재 기준' 표를 갱신한다.

## 기록 형식 (`기록.md`)
| 날짜 시각 | 커밋 | 맵 | 결과 (랩타임 / 진행률) | 충돌·페널티 | 바꾼 것과 이유 |
최신 줄을 위에. 3회 검증은 "3회: a / b / c (최악 x)"로 적는다.

## 보고 형식 (작업을 마칠 때마다)
1. 수정한 파일, 무엇을 왜 바꿨는지 (3줄 이내)
2. 바뀐 상수와 값
3. check_submission / smoke_test 결과
4. 주행 결과 (label, result, 랩타임, 충돌 지점). 최고 기록 갱신이면 3회 검증 기록
5. 다음에 고칠 곳

## 일정
- 12/21~12/25: 각자 개선. 검증된 갱신은 그때그때 보고 → 제출
- 12/26: 최종본 확정 (3회 검증된 최고 기록)
- 12/27: 실험 금지. 대회 마감 23:59:59
