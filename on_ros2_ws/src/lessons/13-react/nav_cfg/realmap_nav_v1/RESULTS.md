# NAV-14B-01 결과 — 지도 B Nav2 격리 모의 (2026-12-10, Claude)

**판정: RPP·DWB 모두 "모의 통과".** 팀 평가표 Nav 증빙이나 실물 Nav2 근거로 쓰지 않습니다(N5·D4). 수거함 위치는 bin 명목(layout fit inverse)이고 strict 도달 근거가 아닙니다.

- **원래 목표 can (1.35, .13)은 실행 전 불가입니다.** 0-DE J2(i)와 같은 I1 구석 기하가 원인입니다. 차체 뒤가 I1 칸막이 격자와 겹쳐 여유가 0입니다. pet 목표는 그 대안이며, pet 결과를 can 도달 근거로 쓰지 않습니다(Lv3 D2).
- can 접근은 Nav2 목표가 아니라 /robot_task 근접 정렬(C6 아래)로 나중에 설계합니다(D5).
- 실행 범위:
  - prereg pet_v1 2b825d21, APPROVED.json e8f16b3b에 이 SHA 하나만 넣었습니다.
  - RPP 1회 → 관문 충족 → DWB 1회. 재실행·튜닝은 없었습니다.
  - 도메인 77, systemd-run MemoryMax 4G scope 안에서 실행했습니다.
  - GPU compute 프로세스 0을 확인했습니다.

| 항목 | RPP `20261210T000332_rpp_3c5ebc87` | DWB `20261210T000435_dwb_d19c3b0e` |
|---|---|---|
| 준비 (ready까지) | 5.89 s | 5.71 s |
| action 결과 | succeeded | succeeded |
| xy 오차 / yaw 오차 (기준 .12 / .20) | .089 m / .057 rad | .074 m / .038 rad |
| 충돌 tick | 0 | 0 |
| 표본 최소 여유 (.1 s 자세, 차체 사각만) | .217 m | .214 m |
| 주행거리 / 누적 회전 | 1.232 m / 1.127 rad | 1.276 m / 1.684 rad |
| 걸린 시간 / 첫 명령 지연 | 21.2 s / .603 s | 19.9 s / .605 s |
| /nav_cmd_vel 수신 간격 p95 / max | .100 / .102 s | .100 / .101 s |
| /cmd_vel 발행자 검사 (정확히 pi_exec 하나) | 24/24 통과 | 22/22 통과 |
| /nav_cmd_vel 발행자 | velocity_smoother | velocity_smoother |
| N3: pi_exec 도메인 77 / nav_bridge --dry 없음 / Pi safety·stop_dist | 예 / 예 / true·.30 | 예 / 예 / true·.30 |
| Pi BLOCK 줄 / missed rate 경고 | 0 / 0 | 0 / 0 |
| 도메인 위반 / 정리 잔류 / 정리 뒤 node list | 0 / 0 / 비어 있음 | 0 / 0 / 비어 있음 |
| metrics.json SHA | 1846ddad | 0db54368 |

- 실행 뒤 /proc에서 ROS_DOMAIN_ID=77 프로세스 0을 확인했습니다.
- requests 임시 폴더는 각 회차 정리 때 삭제했습니다.
- 그림: 각 회차 폴더의 `overview.png`(경로와 격자). 사전 검사 그림은 `artifacts/nav14b_v1/prereg_*_overview/overview.png`.
- 한계:
  - 모의는 위치 추정 잡음(odom .02)만 넣었습니다. 팔 돌출(drive 자세)은 모형에 없습니다(N1).
  - 여유는 .1 s 표본 기준이며, 연속 쓸린 영역은 보장하지 않습니다.
  - 지도 B 한 가지, 출발점 1개, 목표 1개입니다.
- 원본 불변:
  - compare_dwb_rpp/*, lidar_explore_mock.py, nav_bridge.py, nav2_lab.launch.py, rpp/dwb_draft.yaml은 12-02 SHA 그대로입니다.
  - pi_exec_cont.py는 12-02 뒤 다른 작업으로 바뀐 df5e4ec7이며, 이번 작업에서는 손대지 않았습니다.
- 파일:
  - `realmap_nav_core.py` c7cee7ff, `realmap_mock.py` 4a4d2522, `realmap_observer.py` 59e35648, `test_realmap_nav.py` 586a4a92(12/12).
  - `run_realmap_nav.py` **06d2bcda**: 승인본 a4479421에 Lv3 D3 "정리 뒤 node list 기록"만 더한 판입니다.

- **Lv3 최종 확인(12-10): 승인, 수정 없음. NAV-14B-01 종료.** 이 결과는 "모의 통과, 명목 pet 목표"일 뿐이다. 실물 Nav2·팀 Nav 증빙·can 도달 근거가 아니다. 팔 돌출과 회복 횟수는 계측하지 않았다(모르는 값). 추가 실행·튜닝은 새 요청으로 올린다.
