# 실기 순찰 성공: patrol-1214-010254

- 2026-12-14 01:02:54 시작, 16.2분. 찾은 물품 3개, 3개 모두 맞는 수거함에 넣고 완료 판정.
- 실행: `python3 simulation_vla_ws/learning/mission.py patrol --detector` (학생 정책 `p3-student-v9.pt`)
- 코드: `simulation_vla_ws/`의 `1849af4` 시점과 같음

| # | 물품 | 도면 위치 (mm) | 집기 확인 | 수거함 완료 판정 |
|---|---|---|---|---|
| 1 | 캔 세움 (can_upright 0.96) | (1190, 736) | 그리퍼 +1.4 mm, 0.24 A | 수거함 안 점 1224개, 높이 49 mm |
| 2 | 페트병 세움 (pet_upright 0.96) | (733, 1264) | 그리퍼 +4.0 mm, 0.44 A | 수거함 안 점 2300개, 높이 169 mm |
| 3 | 종이팩 누움 (pack_lying 0.91) | (1589, 1571) | 그리퍼 -5.0 mm, 0.34 A | 수거함 안 점 692개, 높이 158 mm |

## 파일

- `console.log`: 실행 콘솔 출력 (모델 로딩 경고 줄만 뺌)
- `mission.jsonl`, `summary.json`: 단계별 기록, 물품별 결과
- `patrol-plan.png`, `patrol-map.png`: 순찰 정지점 계획, 끝났을 때 지도와 물품
- `survey-*-tag3?.jpg`: 시작 때 수거함 태그 조사 사진 (30 캔, 31 PET, 32 종이팩)
- `item?-dock-look0/1.jpg`: 정밀 접근 관찰 (YOLO 표시)
- `item?-vla-v9.mp4`: VLA v9가 집는 동안의 손목 카메라 영상 (실제 속도, 약 7 fps), `item?-vla-run.json`: 그 실행 설정
- `item?-bin-tag-1.jpg`: 넣기 직전 태그 재확인, `item?-bin-check.jpg`: 넣은 뒤 수거함 안 확인

원본 전체(83 MB, 깊이 npz와 프레임 포함)는 실행 PC `~/waffle_mpx/learning_runs/patrol-1214-010254/`와
백업 `~/waffle_mpx/submission/patrol-1214-010254/`에 있다.
