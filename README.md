# ssafy-race

SSAFY 싸피레이스 [2026 WINTER] 팀 저장소. AirSim 시뮬레이터에서 자율주행 봇의 랩타임을 겨루는 대회이며,
팀원별로 봇을 따로 만든 뒤 가장 좋은 봇 하나를 기준으로 합쳐 정규 리그 **타임어택-싸피(Map 61)** 에 제출한다.

- 최종 제출 마감: 2026-12-27 23:59:59. 마감까지 정규 리그에 **마지막으로 낸 코드**의 결과로 순위 결정, 상위 8팀 결선(2027-01-08)
- 에이전트는 이 README로 위치를 파악하고, **`AGENTS.md`의 규칙을 반드시 따른다** (위반 시 팀 실격)
- 이 저장소의 PDF·가이드는 대외비다. 저장소를 public으로 두지 말 것

## 폴더 지도

```
ssafy-race/
├─ README.md              지금 이 파일. 어디에 무엇이 있는지
├─ AGENTS.md              에이전트 작업 규칙: 금지 사항, 입력/출력 API, 검사 방법, 보고 형식
├─ CLAUDE.md              Claude Code 진입점 (README + AGENTS를 불러옴)
│
├─ bot_python/            ★ 봇 작업 폴더 (실행도 여기서)
│  ├─ KJHver/my_car.py    팀원별 개인 버전 (탐색 단계). 자기 폴더만 수정
│  ├─ LJAver/my_car.py
│  ├─ SJMver/my_car.py
│  ├─ my_car.py           통합본 (기존 계획. 지금은 아래 submission/ 사용)
│  ├─ submission/         ★ 팀원별 에이전트 작업 폴더. 기준 봇·규칙·작업 루프는 submission/README.md
│  │  ├─ claude/          KJH(Claude): my_car.py + 기록.md + MMDD_NNNsec/ 최고 기록 백업 + 실험정리_1220.md
│  │  ├─ codex/           KJH(Codex)
│  │  └─ LJA/, SJM/       팀원별 폴더 (처음 시작할 때 기준 봇을 복사해 만든다)
│  └─ DrivingInterface/   공식 인터페이스(drive_controller.py, airsim). 모든 버전이 공유. 수정 금지
│
├─ tools/sim/             시뮬레이터 자동 주행·측정 (Windows, Python 3.7): race_run.py, set_map.py, logwrap.py
│                          주행 로그 분석: analyze.py, 차선 선택 재계산: lane_replay.py
├─ runs/                  race_run.py 결과 (git 제외)
├─ verify/                시뮬레이터 없이 도는 검사 (어느 OS든 Python 3.7+)
│  ├─ check_submission.py 대회 규칙 위반 정적 검사
│  └─ smoke_test.py       경계 상황 3,000개 입력으로 크래시·출력 범위·속도 검사
│
├─ records/               사람이 적는 기록
│  ├─ 주행기록.md         로컬 시뮬레이터 주행 결과
│  └─ 제출기록.md         서버 제출 이력과 결과
│
├─ docs/                  공식 자료 (읽기 전용)
│  ├─ text/               ← 에이전트는 여기부터 읽는다 (PDF를 텍스트로 옮긴 것)
│  │  ├─ 대회규칙_요약.md       일정, 순위 결정, 제출 횟수, 실격 규칙, 이전 기수 전략, OT 팁
│  │  ├─ 상세가이드_20261113.md 개발 환경, 소스 구조, sensing_info/car_controls 정의, 트랙 소개
│  │  └─ QuickStart_20261113.md 시뮬레이터 설치, settings.json, 단축키
│  ├─ notices/            대회 게시판 공지 원문 (설정파일, 주행Bot 배포)
│  └─ pdf/                원본 PDF (OT 슬라이드, Quick Start, 상세가이드)
│
├─ settings/              맵별 AirSim settings.json (파일명 = map번호_리그명)
├─ templates/             공식 주행봇 템플릿 원본 (Python/Java/C++, 각 1_Basic 샘플 포함). 수정 금지
└─ downloads/             공지 첨부 zip 원본 보관
```

## 무엇을 참고하나 (질문별)

| 알고 싶은 것 | 볼 곳 |
| --- | --- |
| 무엇을 고쳐도 되고 무엇이 실격인가 | `AGENTS.md` 절대 규칙, `docs/text/대회규칙_요약.md` "코드 규칙" |
| `sensing_info` 각 값의 의미·부호 | `AGENTS.md` 입력 표, 자세히는 `docs/text/상세가이드_20261113.md` "차량의 수집/제어 정보" |
| steering·throttle·brake 범위 | `AGENTS.md` 출력, `docs/text/상세가이드_20261113.md` "차량제어" |
| 서버가 내 코드를 어떻게 부르나, 페널티·정지 종료 조건 | `bot_python/DrivingInterface/drive_controller.py`의 `run()` (읽기만, 부모 변수 사용 금지) |
| 출발점이 될 예시 로직 | `templates/Template_Python/1_Basic/my_car.py` (베이직맵 완주 샘플, steering clamp 없음 주의) |
| 다른 팀원은 어떻게 접근했나 | `bot_python/<이니셜>ver/my_car.py` (읽기만, 수정 금지) |
| 맵 특징(도로폭, 길이, 코너) | `docs/text/상세가이드_20261113.md` "트랙 소개" |
| 상위팀 전략, OT 팁 | `docs/text/대회규칙_요약.md` 마지막 두 절 |
| 지금까지의 기록과 문제 구간 | `records/주행기록.md`, `records/제출기록.md` |

## 실행 (사람, Windows)

1. 시뮬레이터 실행 (`run.bat`, 대회 게시판 배포본). 2대 배틀 테스트는 `runsv.bat`
2. `settings/`에서 원하는 맵 파일을 `C:\Users\<계정>\Documents\AirSim\settings.json`으로 복사 → 시뮬레이터 재시작
   - 기본 연습: `map61_타임어택-싸피.json` (PC가 느리면 `map71_...저사양`)
   - 장애물 없는 연습: 아무 파일에서 `"Map"`을 `"60"`으로
3. `bot_python` 폴더에서 실행 (개인 버전은 반드시 `-m` 방식. 그래야 공유 `DrivingInterface`를 찾음)
   ```
   cd bot_python
   python -m KJHver.my_car     # 개인 버전 (LJAver, SJMver도 같은 방식)
   python my_car.py           # 통합본
   ```
   (Python 3.7, `pip install airsim` 필요. 다시 달리려면 시뮬레이터에서 Backspace)

## 검사 (에이전트·사람 공통, 저장소 루트에서)

```
python verify/check_submission.py bot_python/KJHver/my_car.py   # 오류 0개여야 함
python verify/smoke_test.py bot_python/KJHver/my_car.py         # "결과: 통과"여야 함
```
경로만 바꿔 개인 버전·통합본(`bot_python/my_car.py`) 모두 같은 방식으로 검사한다.

통과 후 Map 61 연속 3회 완주를 확인하고 `records/주행기록.md`에 적는다. 제출은 그다음.

## 작업 흐름

| 단계 | 기간 | 수정하는 곳 | 하는 일 |
| --- | --- | --- | --- |
| 1. 탐색 | ~12/14 | 자기 `<이니셜>ver/my_car.py`만 | 각자 Map 61 완주 봇을 처음부터 끝까지 만든다. 기능을 나눠 맡지 않고 접근을 다양하게 |
| 2. 비교 | 12/15 | 없음 | 세 버전을 같은 기준으로 비교: Map 61 3회 주행의 **최악 기록**, 완주율, 충돌 횟수 → `records/주행기록.md` |
| 3. 통합 | 12/15~ | `bot_python/my_car.py` | 1위 버전을 통합본으로 복사. 다른 버전의 좋은 부분을 **하나씩** 옮기고, 옮길 때마다 기록이 나아질 때만 유지 |
| 4. 고도화 | 12/21~12/25 | `bot_python/submission/<폴더>/my_car.py` | 팀원 각자 에이전트에게 기준 봇(현재 205초)을 맡겨 개선. 영역은 나누지 않는다. 최고 기록 갱신 → 3회 검증 → 보고 → 서버 제출 (`bot_python/submission/README.md`) |
| 5. 마감 | 12/26 최종본, 12/27 실험 금지 | 없음 | 정규 리그는 **마지막 제출**이 최종 순위 |

규칙
- 개인 버전끼리 섞어서 합치지 않는다. 기준 봇 하나에 부품을 옮겨 붙인다.
- 검사 2종 통과 + Map 61 3회 완주 전에는 통합본에 넣지 않는다.
- 서버 시험: 탐색 단계의 개인 버전은 **배틀연습-싸피**(같은 싸피맵, 상대 차 있음)나 이벤트 리그(~12/18)에 내서 피드백을 받는다. 정규 리그(타임어택-싸피) 제출은 통합본만.
- 제출한 커밋에 `<폴더>-submit-MMDD-N-<NNN>sec` 태그(예: `claude-submit-1220-2-205sec`), `records/제출기록.md`에 리그·버전과 함께 기록.
- 빈 폴더는 git에 올라가지 않는다. 각 버전 폴더에 `my_car.py`를 넣어야 공유된다.
