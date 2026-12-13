# 평가 판 Pi 미션 폴더 스냅샷 (2026-12-13)

실물 전체 미션 평가 회차와 추가 측정(find_check)이 쓰는 Pi 폴더 `~/p3_firstview_test_362b9b57`의 파일을 Pi에서 그대로 받아 둔 것입니다.
PC 실행기 `lessons/13-react/mission_run_v2/mission_run.py`(a1695546)의 `APPROVED_PI_SHA` 12개와 바이트가 같고, 실행 전에 Pi 쪽 SHA가 이 표와 다르면 실행기가 멈춥니다.

- 실행: PC에서 `bash lessons/13-react/mission_run_v2/mission_all.sh` (평가 회차는 `bag`, 추가 측정은 `measure`). 명령서 `lessons/13-react/MISSION_RUN_V2_COMMANDS_20261211.md`, `lessons/13-react/MEASURE_COMMANDS_20261213.md`.
- Pi에 설치: 이 폴더 파일을 Pi `~/p3_firstview_test_362b9b57/`에 복사(운영 폴더 `~/p3_demo_search`의 launch·사진 기록은 그대로 씀).
- `artifacts/bin_tags_v1/cand5/`의 search_spin·roam_mem·lying_pick은 같은 판의 PC 사본(시험이 이 경로를 읽음).

| 파일 | SHA-256 앞 8자리 |
|---|---|
| bin_tags_mission.json | 74886403 |
| camera_scale.py | 230a8bdd |
| gripper_tip_table_v1.json | 8a361a05 |
| lying_grasp.py | 592d0050 |
| lying_j1.py | f4abbcd6 |
| lying_pick.py | 27270b8f |
| nav_seen.py | 17bed70a |
| orbit_auto_roi.py | 1d2875a6 |
| roam_mem.py | 33da99bd |
| search_spin.py | 98d913fa |
| slip_guard.py | e1ba3027 |
| yolo_check.py | 94e79b7a |
