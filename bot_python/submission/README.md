# 제출본 경쟁 작업 기획서 (Claude vs Codex)

같은 시작 봇에서 출발해 Claude와 Codex(GPT)가 각자 제출본을 개선한다. 사람이 같은 기준으로 비교하고,
더 좋은 쪽을 정규 리그 **타임어택-싸피(Map 61)**에 낸다.

## 한눈에 보기
| 항목 | Claude | Codex |
| --- | --- | --- |
| 제출 파일 (이것만 수정) | `bot_python/submission/claude/my_car.py` | `bot_python/submission/codex/my_car.py` |
| 기록 파일 | `bot_python/submission/claude/기록.md` | `bot_python/submission/codex/기록.md` |
| 작업 브랜치 | `claude/submit` | `codex/submit` |
| 실행 모듈 | `submission.claude.my_car` | `submission.codex.my_car` |

- 시작점: 두 파일 모두 KJH 버전(`bot_python/KJHver/my_car_KJHver.py`, 커밋 `d182f21`)을 그대로 복사한 것.
  Map 71 기준 4회 연속 완주, 랩타임 243.3 / 249.1 / 249.8 / 251.4초.
- 파일 이름이 `my_car.py`라서 **그대로 서버에 업로드**할 수 있다. 다른 파일에 의존하면 안 된다.
- 마감: **2026-12-23(수) 오전**까지 개발. 이후 사람이 판정하고 12/23~24에 최종 제출(대회 마감 12/27 23:59:59).

## 규칙
`AGENTS.md`의 절대 규칙(위반 시 팀 실격)을 그대로 따른다. 특히:
1. 제출 파일 안에서도 import 구문, `__init__`의 편집 영역, `control_driving` 내부, custom 함수/클래스만 고친다.
   `if __name__ == '__main__':` 블록과 `set_player_name`은 그대로 둔다.
2. 부모 클래스 변수는 `self.half_road_limit`만. `way_points`, `all_obstacles`, `client` 등은 읽지도, 값을 하드코딩하지도 않는다.
3. `run` 등 부모 메서드 override 금지, `time.sleep`·스레드 금지, 표준 라이브러리 + numpy만.
4. 제출본은 `self.is_debug = False`, `self.enable_api_control = True`.

경쟁 규칙
5. **자기 폴더의 두 파일(`my_car.py`, `기록.md`)만 수정**한다. 상대 폴더는 열어서 코드를 참고해도 되나, **수정하지 않는다**.
6. `README.md`, `AGENTS.md`, `tools/`, `verify/`, `records/`, `DrivingInterface/`, 다른 팀원 버전 폴더는 수정하지 않는다(읽기는 가능).
7. 측정 도구(`tools/sim/race_run.py`)가 주는 진행률·충돌 정보는 **분석용**이다. 그 값(장애물 위치, 코스 좌표, 충돌 지점의 진행률 등)을
   봇 코드에 하드코딩하면 규칙 2 위반이다. 봇은 실행 중 받은 `sensing_info`만으로 판단해야 한다.
8. 시뮬레이터는 PC에 하나만 뜬다. 직접 띄우지 말고 항상 `race_run.py`로 돌린다(잠금 파일로 순서를 기다린다).
9. 커밋은 자기 브랜치에만. `main` 직접 push, 다른 브랜치 merge·rebase 금지.

## 환경 (Windows, 처음 한 번)
- 시뮬레이터: 저장소 옆 폴더 `../Simulator` (다른 곳이면 환경변수 `SSAFY_SIM_DIR`에 경로 지정)
- Python 3.7 + 패키지. 이 PC에는 `C:\Users\82109\race-py37`에 이미 있다. 새 PC라면:
  ```
  py -3.7 -m venv <경로>\race-py37
  <경로>\race-py37\Scripts\python.exe -m pip install numpy msgpack-rpc-python pywin32
  ```
  (Python 3.10 이상은 msgpack-rpc-python이 쓰는 tornado 4가 동작하지 않음)
- 맵 선택: `python tools/sim/set_map.py 61` 또는 `71`. 이 노트북은 Map 61에서 렉이 커서(센서 갱신 10~16% 지연)
  **개발은 Map 71**(같은 트랙·장애물의 저사양판)로 한다. 성능이 충분한 PC면 61.

## 작업 루프 (한 번에 한 가지)
1. 최근 주행 로그에서 시간을 가장 많이 잃는 곳 하나를 고른다(충돌·멈춤·과감속·저속 구간).
   - `runs/<label>/result.json`: 결과, 충돌 지점(진행률, 물체 이름)
   - `runs/<label>/tick.jsonl`: 틱마다 입력·출력 (키 설명은 `tools/sim/logwrap.py` 맨 위)
2. 그 원인 하나만 고친다. 상수는 `__init__`에 이름 붙여 두고, 왜 바꿨는지 주석을 단다.
3. 정적 검사 2종 (저장소 루트):
   ```
   python verify/check_submission.py bot_python/submission/<이름>/my_car.py   # 오류 0개
   python verify/smoke_test.py bot_python/submission/<이름>/my_car.py         # 결과: 통과
   ```
4. 시뮬레이터 주행 (저장소 루트, Python 3.7로. 1회 약 5분):
   ```
   <race-py37>\Scripts\python.exe tools/sim/race_run.py --module submission.<이름>.my_car --label <이름>-<번호> --map 71
   ```
5. 좋아졌으면 남기고 커밋, 나빠졌으면 되돌린다. 랩타임은 ±3초쯤 흔들리니 한 번 결과로 단정하지 말 것.
6. `기록.md`에 한 줄 추가한다.
7. 후보가 생기면 **3회 연속** 돌려 최악 기록을 적는다. 3회 모두 완주해야 후보로 인정.

## 판정 (사람이 함)
- 같은 PC, 같은 맵에서 각 후보 3회 주행.
- 1순위 3/3 완주, 2순위 **3회 중 최악 랩타임**이 짧은 쪽, 3순위 충돌·페널티 수.
- 정적 검사 2종을 통과하지 못하거나 규칙을 어기면 실격.

## 기록 형식 (`기록.md`)
| 날짜 시각 | 커밋 | 맵 | 결과 (랩타임 / 진행률) | 충돌·페널티 | 바꾼 것과 이유 |
최신 줄을 위에. 3회 후보 측정은 "3회: a / b / c (최악 x)"로 적는다.

## 보고 형식 (작업을 마칠 때마다)
1. 수정한 파일, 무엇을 왜 바꿨는지 (3줄 이내)
2. 바뀐 상수와 값
3. check_submission / smoke_test 결과
4. 주행 결과 (label, result, 랩타임, 충돌 지점)
5. 다음에 고칠 곳

---

## 에이전트에게 줄 프롬프트

아래 블록을 각 에이전트 첫 메시지로 붙여 넣는다. `<이름>` 부분만 다르다.

### Codex (GPT)
```
너는 SSAFY 싸피레이스 자율주행 봇 대회에 나가는 팀의 개발 에이전트다. 같은 시작 봇으로 Claude와 경쟁한다.

1. 먼저 README.md, AGENTS.md, bot_python/submission/README.md를 끝까지 읽어라. 규칙을 어기면 팀이 실격된다.
2. git switch -c codex/submit (이미 있으면 git switch codex/submit)
3. 네가 수정할 파일은 bot_python/submission/codex/my_car.py 와 bot_python/submission/codex/기록.md 두 개뿐이다.
   bot_python/submission/claude/ 폴더는 열어서 코드를 참고해도 되나, **수정하지 않는다**.
4. 목표: Map 61(이 PC에서는 Map 71로 측정) 1랩을 3회 연속 완주하면서 '3회 중 최악 랩타임'을 줄인다.
   현재 시작점은 약 243~251초다.
5. 기획서의 작업 루프대로 한 번에 한 가지씩 고치고, 매번 정적 검사 2종과 tools/sim/race_run.py 주행으로 확인하라.
   시뮬레이터는 race_run.py로만 돌린다. Python은 C:\Users\82109\race-py37\Scripts\python.exe 를 쓴다.
6. 주행 측정에서 얻은 장애물·코스 정보를 봇 코드에 하드코딩하지 마라. 봇은 sensing_info만으로 판단해야 한다.
7. 개선이 확인될 때마다 기록.md에 적고 codex/submit 브랜치에 커밋·push 하라. main에는 push 하지 마라.
8. 마감은 2026-12-23 오전이다. 끝나면 기획서의 보고 형식으로 보고하고, 3회 연속 측정한 최종 후보 커밋을 알려라.
```

### Claude
```
너는 SSAFY 싸피레이스 자율주행 봇 대회에 나가는 팀의 개발 에이전트다. 같은 시작 봇으로 Codex(GPT)와 경쟁한다.

1. 먼저 README.md, AGENTS.md, bot_python/submission/README.md를 끝까지 읽어라. 규칙을 어기면 팀이 실격된다.
2. git switch -c claude/submit (이미 있으면 git switch claude/submit)
3. 네가 수정할 파일은 bot_python/submission/claude/my_car.py 와 bot_python/submission/claude/기록.md 두 개뿐이다.
   bot_python/submission/codex/ 폴더는 열어서 코드를 참고해도 되나, **수정하지 않는다**.
4. 목표: Map 61(이 PC에서는 Map 71로 측정) 1랩을 3회 연속 완주하면서 '3회 중 최악 랩타임'을 줄인다.
   현재 시작점은 약 243~251초다.
5. 기획서의 작업 루프대로 한 번에 한 가지씩 고치고, 매번 정적 검사 2종과 tools/sim/race_run.py 주행으로 확인하라.
   시뮬레이터는 race_run.py로만 돌린다. Python은 C:\Users\82109\race-py37\Scripts\python.exe 를 쓴다.
6. 주행 측정에서 얻은 장애물·코스 정보를 봇 코드에 하드코딩하지 마라. 봇은 sensing_info만으로 판단해야 한다.
7. 개선이 확인될 때마다 기록.md에 적고 claude/submit 브랜치에 커밋·push 하라. main에는 push 하지 마라.
8. 마감은 2026-12-23 오전이다. 끝나면 기획서의 보고 형식으로 보고하고, 3회 연속 측정한 최종 후보 커밋을 알려라.
```

> 두 에이전트를 같은 PC에서 동시에 돌리면 시뮬레이터 차례를 기다리느라 각자 속도가 절반쯤 된다.
> 공정하게 하려면 번갈아 돌리거나, 같은 시간만큼 돌린다.
