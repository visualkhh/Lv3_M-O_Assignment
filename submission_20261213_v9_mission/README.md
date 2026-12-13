# 2026-12-13 실기 미션 제출본 (v9 학생, 순찰 미션)

12-13 밤 실기 순찰(`mission.py patrol --detector`)을 돌린 코드의 스냅샷입니다.
다른 폴더와 겹치지 않게 이 폴더 안에 `simulation_vla_ws/`의 코드·설정·문서(텍스트)만 복사했습니다.
영상·GIF·USD 바이너리·학습 체크포인트는 넣지 않았습니다.

- 기준: `feature/simulation-vla-v9-mission` 브랜치 `f06edec` + 12-13 작업분(아직 브랜치에 커밋 전)
- 학생 정책: `p3-student-v9.pt` (저장소 밖, `~/waffle_mpx/learning_runs/`)
- 실행: `python3 simulation_vla_ws/learning/mission.py patrol --detector`
- 테스트: `python3 -m pytest learning/test_precise_dock.py learning/test_mission.py learning/test_patrol.py learning/test_mission_search.py learning/test_drive_guard.py tools/test_unmapped_cloud.py` (114 passed)

## 12-13에 바뀐 점

- 수거함 태그 조사: 수거함마다 정면 0.8-1.1 m에서 한 번씩 보고, 못 보면 자리를 옮겨 두 번 더 봄. 조사 자리는 벽에서 15 cm, I1 칸막이 끝은 시선에서 10 cm 띄움. Nav2 비용지도에서 막힌 자리(비용 90 이상)는 다음 후보로 바꿈. 이동할 때는 팔을 접음.
- 수거함 넣기: 넣기 직전에 항상 태그를 다시 읽어 위치를 고침(AMCL 오차 상쇄). 투입 위치까지 못 가면 그 자리에서 팔을 최대 36 cm까지 IK로 뻗어 넣음. 태그로 찾은 수거함 위치를 라이다 보호 지도에 추가. 완료 판정 높이 기준 1.5 → 3.5 cm(빈 수거함 바닥판 오판정 방지).
- 물품 찾기: 멀리 탐지한 물품은 55 cm까지 다가가서 다시 봄(이전 70 cm). 탐지기가 이름 붙인 물품은 벽에 붙어 있어도 후보로 남김. 벽을 따라 누운 물품은 위에서 눌러 15 cm 끌어낸 뒤 집기 시도.
- 정밀 접근(precise_dock): 도킹 이동 허용 0.45 → 0.75 m. 판별이 불확실해도 그 종류 물품이 하나뿐이면 진행. 확인·보정·인계 주행이 라이다 보호에 막히면 그 자리에서 이어 감(`--strict`로 이전 동작).
- 소리: OpenCR 부저 멜로디 6("OK", 펌웨어 `tools/opencr_firmware/`, 플러그인 패치 `tools/opencr_sound.patch`)을 VLA 시작·태그 확인·물체 확정 때 울림. 엔터 입력을 기다릴 때는 PC에서 띠링(`learning/pc_chime.py`, `PROJECT3_CHIME=0`으로 끔).

자세한 내용: `simulation_vla_ws/docs/v9-mission.md`
