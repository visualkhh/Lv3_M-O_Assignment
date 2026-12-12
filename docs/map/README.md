# docs/map — 경기장 지도 · 사진

발제문 6️⃣ "팀 후보 도면 · 선정 도면": 도면 파일에 버전을 표시하고 실제 경기장 사진을 첨부한다.

| 파일 | 내용 | 담당 |
|---|---|---|
| `arena_photo_01.png` | 실제 경기장 사진(510×534). 회색 아크릴 벽 + 파란 기둥, 회색 카펫 바닥. TurtleBot3 + OpenManipulator-X가 손목 D435로 콜라 캔을 집는 장면이고, 앞쪽에 포켓몬 소다 페트가 있다 | 김현하 |
| `arena_map_v1.pgm` · `arena_map_v1.yaml` | 경기장 격자 지도 v1. 68×60칸, 0.05 m/칸(3.4 × 3.0 m), origin (−0.5, −0.5), trinary. 출처: 김현하 개인 구현 srf-recycling-ws `artifacts/maps/recycling_facility/map.pgm`(SHA-256 `933c54fb…`이 같음) | 김현하 |
| `arena_map_v1_preview.png` | 위 pgm을 8배로 키워 PNG로 바꾼 미리보기(GitHub에서 pgm이 안 보여서 추가). 검정 = 벽, 흰색 = 빈 바닥, 회색 = 모름 | 김현하 |

## arena_map_v1 내용

![arena_map_v1](arena_map_v1_preview.png)

- **좌표계 = 설치도(layout) 좌표계**: 지도의 벽 칸은 x 0.075 ~ 2.325 m, y 0.025 ~ 1.975 m이다. 명목 설치도 `ros2_ws/src/lessons/13-react/nav_cfg/real_maps/p3_layout_nominal_v1.json`의 바깥 벽(x 0.075 ~ 2.325)과 같다. 출발 ▶은 (0.55, 0.55)이다.
- 지도에 보이는 것:
  - 바깥 벽
  - 칸막이 2개: 위쪽 I2 x ≈ 0.825, 아래쪽 I1 x ≈ 1.575
  - 오른쪽(x ≈ 2.2) 수거함 자리 3칸: 아래부터 캔 30 · 페트 31 · 종이팩 32. 수거함은 [01_mission_map.md §2](../01_mission_map.md#2-맵--시작-배치) 참고
- **센서로 만든 SLAM 지도가 아니다.** srf 시뮬레이터 미로 배치(`RecyclingLayout`)를 5 cm 칸으로 그린 "진실 지도"(연습용)이고, 만든 규칙은 srf `artifacts/maps/README.md`에 있다.
  - 벽 · 기둥 · 수거함 벽처럼 움직이지 않는 것만 칠한다.
  - 높이 5 cm 이하(수거함 입구 턱)와 상자 · 물품은 칠하지 않는다.
  - 미로 밖은 모름으로 둔다.
- 발제문 SLAM 항목(실물 센서 지도 + 실측 비교)에는 따로 센서 지도가 필요하다.
