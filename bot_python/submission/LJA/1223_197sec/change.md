# 1223_197sec (LJA) — 장애물 없는 구간 레이싱 라인

기준 봇: `claude/1221_196sec_b` (이 PC Map 71 3회: 199.1 / 198.4 / 198.3, 최악 199.1).

## 기록
| 주행 | 맵 | 결과 | 충돌·페널티 |
| --- | --- | --- | --- |
| LJA-b02-switchcap | 71 | 197.1초 / 100%, 완주 (속도 기반 196.0초) | 충돌 0, 페널티 0 |
| 3회 검증 | 71 | (진행 중) | |

## 바꾼 것과 이유
1. **장애물 없는 구간에서 레이싱 라인** (`LINE_CLEAR_DIST` 80m 안에 장애물이 없을 때만)
   - 전방 200m 중앙선(way-point 꺾은선: 첫 way-point까지 `distance_to_way_points[0]`, 그다음 10m마다 `track_forward_angles[i]` 방향)에서
     5m 간격 점의 옆 거리를 '2차 차분 제곱합 최소'(≈곡률 최소) QP로 푼다. 조향은 그 경로 위 lookahead 점으로 pure pursuit(기존과 같은 상수).
   - 속도는 기존 `compute_target_speed`와 같은 규칙(반경 40m 이상 + 장애물 없음 → 그립 24, 아니면 16 / 장애물 없음 → 감속도 15, 아니면 12)을
     중앙선 대신 라인의 반경(30m 현 3점 원)에 적용.
   - 코드는 `1221_203sec`(LJA 레이싱 라인 봇)에서 가져옴. 거기서는 장애물 구간에서 손해, 코너를 넓게 도는 구간에서 이득이었다.
   - 장애물이 80m 안에 있으면 기존 196sec_b 로직 그대로.
2. **전환 지점 뒤 코너는 기존 속도 상한** (`LINE_SWITCH_PAD` 30m)
   - 가장 가까운 장애물 - 80m - 30m 보다 먼 코너는 기존 `compute_target_speed`(중앙선 반경)를 상한으로 (`from_dist` 인자 추가).
   - 이유: LJA-b01(1번만)은 201.4초. 라인 반경으로 빠르게 달리다 장애물이 80m 안에 들어와 기존 방식으로 바뀐 직후 감속이 늦어
     64.8% 도로 이탈(페널티 7틱), 78.6% Cylinder97_73 충돌.

## 바뀐 상수 (새로 추가)
LINE_ON True, LINE_CLEAR_DIST 80, LINE_SWITCH_PAD 30, LINE_DS 5, LINE_EDGE 0.5, LINE_HEAD_W 0, LINE_REG 0.001, LINE_QP_ITERS 30,
LINE_GRIP 16, LINE_CHORD 3, LINE_SPEED_FROM 4, WP_FIRST_DEFAULT 5. 기존 상수는 바꾸지 않음.

## 검사
- check_submission: 오류 0개, 경고 0개
- smoke_test: 통과 (p99 1.0ms)

## 구간 (LJA-b02 vs LJA-b196-1, 속도 기반)
빨라진 곳: 81%(-0.8), 80%(-0.4), 23~24%, 61%, 99%. 느려진 곳: 66%(+0.5), 14%, 42%(+0.3).
