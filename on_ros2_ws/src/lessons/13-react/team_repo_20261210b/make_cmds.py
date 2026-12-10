#!/usr/bin/env python3
"""팀 저장소 올리기 명령서 생성기 (2026-12-10 밤, 새 세션).

- 묶음마다 <이름>.sha256(올릴 파일 + 지금 SHA256)을 이 폴더에 쓰고,
  lessons/13-react/TEAM_REPO_GIT_20261210b.md 명령서를 다시 만든다.
- Claude는 git에 올리지 않는다. 명령서는 사용자가 실행한다.
- 다른 세션이 파일을 바꾸면 sha256sum -c 가 실패하므로, 그때 이 스크립트를 다시 돌린다.
실행: python3 lessons/13-react/team_repo_20261210b/make_cmds.py
"""
import glob
import hashlib
import os
import sys

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..', '..'))
OUT = os.path.dirname(os.path.abspath(__file__))
DOC = os.path.join(REPO, 'lessons', '13-react', 'TEAM_REPO_GIT_20261210b.md')
MAX = 1024 * 1024  # 1 MiB 넘는 파일은 올리지 않는다
SKIP_EXT = {'.jpg', '.jpeg', '.png', '.zip', '.urdf', '.mcap', '.db3', '.bag', '.pyc'}
# 12-10 밤 늦게 사용자: "npz차단이 … 우리 규칙이면 … 굳이 막을이유없으면 막지마" → on_ros2_ws/src/.gitignore의 *.npz·*.npy 줄을 뺀다(1단계).
#   큰 특징 파일은 아래 MAX(1 MiB)가 그대로 막는다. Lv3 확인.
URDF_OK = ('artifacts/pi_runtime_snapshot_20261210/',)   # Pi 실행에 쓰는 r6.urdf 사본은 올림(다른 URDF 사본은 기록이라 제외)
HOLD = {}   # 12-10 밤 늦게: 「VLA 261210 1」이 search_spin을 놓음(끝 87db2d26, nav_seen fcdedd09)
GITIGNORE_SRC = 'lessons/13-react/team_repo_20261210b/on_ros2_ws_src.gitignore'   # 팀 on_ros2_ws/src/.gitignore 새 판
SECRET_PAT = (r'password\s*[:=]', r'passwd\s*[:=]', r'sshpass\s+-p', r'api[_-]?key\s*[:=]', r'secret\s*[:=]',
              r'begin [a-z ]*private key', r'hf_[a-z0-9]{30,}', r'ghp_[a-z0-9]{30,}', r'sk-[a-z0-9]{30,}', r'aws_secret')

L = 'lessons/13-react/'
D = L + 'demo_nav_pick_test_20261207/'

BUNDLES = [
    ('npy-backfill',
     '12-09에 올린 실행 기록 안의 지도 격자 npy 11개(777 KB, waffle 원본과 같음). 예전 우리 .gitignore 규칙 때문에 빠졌던 것이라, 차단을 없앤 뒤 팀 폴더에 "??"로 드러남',
     'chore(runs): 이미 올린 12-07 실행 기록의 지도 격자 npy 보충(예전 .gitignore 규칙으로 빠졌던 것)',
     [l.strip() for l in open(os.path.join(OUT, 'npy_backfill_list.txt'), encoding='utf-8') if l.strip()]),
    ('search-spin-1210',
     '집기·수거함 넣기 실행 묶음: search_spin {search_spin}(TEACH-V2 단계 기록·SNAPHOME 처짐 누적 수정·CUTLOOK 잘린 물품 확인·BIN-NEAR-FIT·속도 2배·원위치(BIN-RESET·RESET-02)·벽 앞 덩어리 나누기·episode 필드·콜라 색 확인 포함, 12-10 밤 Pi 설치본)·nav_seen {nav_seen}·auto_teach {auto_teach}·auto_teach_pull(저장소 기준 경로)·bin_tags {bin_tags}·설치 스크립트 {install}·360 launch 생성기, 시험·diff·요청서·명령서, 투명 페트 설계·확인, arm_watch (모두 Lv3 승인본, 12-10 19:00 Pi 설치됨)',
     'feat(search-spin): 수거함 AprilTag 식별·본 바닥 지도·라이다 정합·CPU 줄이기·자동 집기 교사·대기 정책·360 launch·처짐 누적 수정·잘린 물품 확인·수거함 가까이 맞춤·원위치·벽 앞 나누기·색 확인 (search_spin {search_spin}·nav_seen {nav_seen})',
     [D + 'pi/search_spin.py', D + 'pi/nav_seen.py', D + 'pi/auto_teach.py', D + 'pi/auto_teach_pull.py',
      D + 'pi/bin_tags.json', D + 'pi/install_grip_table_to_pi.sh', D + 'pi/make_demo_launch.py',
      D + 'pi/make_demo_launch_360.py', D + 'DEMO_TONIGHT_COMMANDS.md', D + 'llm_pick_item_test.py',
      D + 'tests/test_approach_guardmap.py', D + 'tests/test_auto_teach.py', D + 'tests/test_bin_deliver.py',
      D + 'tests/test_bin_look.py', D + 'tests/test_block_reloc.py', D + 'tests/test_carry_detour.py',
      D + 'tests/test_guard.py', D + 'tests/test_hangup_stop.py', D + 'tests/test_install_sim.py',
      D + 'tests/test_lo_replay.py', D + 'tests/test_lo_solver.py', D + 'tests/test_nav_seen.py',
      D + 'tests/test_photo_log.py', D + 'tests/test_pick360.py', D + 'tests/test_pick_measure_b1.py',
      D + 'tests/test_search_spin_logic.py', D + 'tests/test_teach_phases.py', D + 'tests/test_llm_pick_cmd.py',
      D + 'tests/test_auto_teach_pullpath.log', L + 'TEACH_V2_REQUEST_20261210.md', L + 'LLM_PICK_TEACHV2_*.diff',
      L + 'PET_TRANSPARENT_DESIGN_20261210.md', 'artifacts/pet_floor_check_v1/*',
      L + 'SEARCH_SPIN_SNAPHOME_66da2854_to_aec3f922.diff', D + 'tests/test_snap_home.py',
      L + 'SEARCH_SPIN_CUTLOOK_c9e04ce3_to_9ffda98c.diff', D + 'tests/test_cut_look.py', L + 'SEARCH_SPIN_BINNEAR_*.diff', L + 'NAV_SEEN_BINNEAR_*.diff', L + 'SEARCH_SPIN_NEARLOOK_*.diff', L + 'SEARCH_SPIN_SEENSTART_*.diff', L + 'NAV_SEEN_SEENSTART_*.diff', D + 'tests/test_seen_start.py', D + 'tests/data/seenmap_20261210T194612.npz', L + 'NAV_SEEN_SELFMASK_*.diff', L + 'SEARCH_SPIN_SPEEDX2_*.diff', L + 'PI_EXEC_CONT_SPEEDX2_*.diff', D + 'pi/pi_exec_cont.py', D + 'pi/install_speed_x2_to_pi.sh', D + 'tests/test_speed_x2.py', D + 'tests/test_bin_deliver.py', D + 'tests/test_self_mask.py', D + 'tests/data/ep194610_0000*_depth.png',
      D + 'tests/test_bin_near_fit.py', L + 'auto_teach_replay_item.py', L + 'floor_pitch_check.py',
      L + 'SEARCH_SPIN_*.diff', L + 'NAV_SEEN_*.diff', L + 'AUTO_TEACH_WAIT_*.diff',
      L + 'INSTALL_GRIP_TABLE_AUTOTEACH2.diff', L + 'MAKE_DEMO_LAUNCH_NORELAY_*.diff', L + 'PHOTO_LOG_*.diff',
      L + 'AUTO_TEACH2_REQUEST_20261210.md', L + 'AUTO_TEACH_COMMANDS_20261210.md',
      L + 'BIN_LOOK_RUN_COMMANDS_20261210.md', L + 'BIN_LOOK_V1_CRITERIA.md', L + 'BIN_LOOK_V1_REPORT_20261210.md',
      L + 'BIN_V2_REQUEST_20261209.md', L + 'CPU_GUARD_REQUEST_20261210.md', L + 'FIRST_BIN_RUN_COMMANDS_20261210.md',
      L + 'bin_carry_fcl_v1.py', L + 'bin_look_v1_calc.py',
      L + 'arm_watch.py', L + 'test_arm_watch.py', L + 'ARM_WATCH_STALE_*.diff',
      L + 'BIN_RESET_REQUEST_20261210.md', D + 'tests/test_bin_reset.py',
      L + 'WALL_SPLIT_REQUEST_20261210.md', D + 'tests/test_wall_split.py', D + 'tests/test_episode_fields.py',
      L + 'ITEM_COLOR_REQUEST_20261210.md', D + 'tests/test_item_color.py',
      L + 'BIN_RESET2_REQUEST_20261210.md', D + 'tests/data/seenmap_reset_211025.npz', D + 'tests/data/reset_211025_trail.json']),
    ('evidence-1210',
     '12-08~10 실물 실행 기록·재현 근거(사진 jpg·png, URDF 사본, 1 MB 넘는 로그 제외): 수거함 v2 시험 로그와 이전 search_spin 사본, BIN-LOOK FCL 결과, AprilTag·정렬·통로·들기 확인 기록, 본 바닥(odom 회전 과대) 측정, 사진 로그 시험, 실행 보고서 json',
     'docs(evidence): 12-08~10 실물 집기·수거함 실행 기록과 재현 근거(사진 제외)',
     ['artifacts/bin_v2_20261209/*', 'artifacts/bin_look_v1/result.json', 'artifacts/bin_look_v1/tests/*',
      'artifacts/bin_look_v1_k480wrong/result.json', 'artifacts/bin_tag_v1/**/*', 'artifacts/seen_floor_v1/**/*',
      'artifacts/photo_log_v1/tests/*', 'artifacts/apriltag_ref_check_20261210/RESULT.md',
      'artifacts/first_bin_20261210/reports/*', 'artifacts/demo_photos/**/*.json',
      'artifacts/search_spin_b1_20261210/*']),
    ('mission-run',
     'mission_run_v1 실행기·시험·수정 근거표 (Lv3 MISSION-RUN-V1 승인, --run은 물품 1개)',
     'feat(mission-run): 미션 실행기 v1(물품마다 Pi search_spin --pick --bin 1회, dry 기본, 종료 코드별 정지)',
     [L + 'mission_run_v1/MISSION_RUN_V1_FIX.md', L + 'mission_run_v1/mission_run.py',
      L + 'mission_run_v1/test_mission_run.py']),
    ('nav14b',
     '지도 B Nav2 모의 도구 6개·prereg 보고서·prereg JSON·실행 2회의 지표·manifest (모의 통과일 뿐, 실물 Nav 증빙 아님)',
     'feat(nav14b): 실제 지도 B Nav2 모의(RPP·DWB 모의 통과, can 목표 실행 전 불가) 도구·prereg·결과',
     [L + 'nav_cfg/realmap_nav_v1/RESULTS.md', L + 'nav_cfg/realmap_nav_v1/realmap_mock.py',
      L + 'nav_cfg/realmap_nav_v1/realmap_nav_core.py', L + 'nav_cfg/realmap_nav_v1/realmap_observer.py',
      L + 'nav_cfg/realmap_nav_v1/run_realmap_nav.py', L + 'nav_cfg/realmap_nav_v1/test_realmap_nav.py',
      L + 'NAV14B_PREREG_REPORT_20261210.md', 'artifacts/nav14b_v1/APPROVED.json',
      'artifacts/nav14b_v1/prereg_can_v1.json', 'artifacts/nav14b_v1/prereg_pet_v1.json']
     + ['artifacts/nav14b_v1/%s/%s' % (r, f)
        for r in ('20261210T000332_rpp_3c5ebc87', '20261210T000435_dwb_d19c3b0e')
        for f in ('metrics.json', 'manifest.json', 'run_result.json', 'n3_record.json', 'cleanup.json')]),
    ('crushed-360',
     '찌그러짐 색인 v2(12-09 그리퍼 마스크)·480→360 변환·360 평가 도구와 prereg·결과·E3 분할·640×360 색인/상자 검토 v3와 그 규칙·결과 (Lv3 승인). 사진·특징 npy 제외',
     'feat(crushed-360): 찌그러짐 색인 v2·640×360 변환·평가 v2_360(E0′·E1·E2)·E3 분할·360 색인 v3',
     [L + 'CRUSHED_E3_REQUEST.md', L + 'make_gripper_mask_1209.py', L + 'crushed_box_review_v2.py',
      L + 'crushed_index_v2.py', L + 'crushed_e3_split_v1.py', L + 'test_crushed_index_v2.py',
      L + 'CRUSHED_360_REQUEST_20261209.md', L + 'tests/test_crushed_convert_360.py', L + 'crushed_convert_360.py',
      L + 'CRUSHED_360_PREREG_V2_REPORT_20261209.md', L + 'tests/test_crushed_eval_v2_360.py',
      L + 'crushed_eval_v2_360.py', L + 'CRUSHED_EVAL_V2_360_K1_2d0d572c_to_new.diff', L + 'crushed_index_v3_360.py',
      L + 'crushed_box_review_v3_360.py', L + 'make_gripper_mask_360.py', L + 'test_crushed_index_v3_360.py',
      L + 'test_crushed_index_v3_360.log', L + 'CRUSHED_INDEX_V3_I2_*.diff',
      'artifacts/crushed_e3_v1/CRUSHED_E3_SPLIT_v1.json', 'artifacts/crushed_eval_v2_360/prereg_v2.json',
      'artifacts/crushed_eval_v2_360/prereg_v3.json', 'artifacts/crushed_eval_v2_360/RESULTS.md',
      'artifacts/crushed_eval_v2_360/results.json', 'artifacts/crushed_eval_v2_360/e0_reference.json',
      'artifacts/crushed_eval_v2_360/frozen.json', 'artifacts/crushed_eval_v2_360/convert_done.json',
      'artifacts/crushed_eval_v2_360/extract_crushed.json', 'artifacts/crushed_eval_v2_360/extract_synth.json',
      'artifacts/crushed_index_v2/RULES_v2.json', 'artifacts/crushed_index_v2/INDEX_crushed_v2.json',
      'artifacts/crushed_index_v2/DRAFT_crushed_v2.json', 'artifacts/crushed_index_v2/capture_notes.json',
      'artifacts/crushed_index_v2/gripper_mask_1209_open.json', 'artifacts/crushed_index_v2_360/CONVERT.json',
      'artifacts/crushed_360_prep/check_d7b7fcf6.json',
      'artifacts/crushed_360_prep/test_crushed_convert_360_d7b7fcf6.log',
      'artifacts/crushed_index_v3_360/*.json', 'artifacts/crushed_index_v3_360/review/*']),
    ('crushed-e3-360',
     '찌그러짐 E3 360 평가 도구·시험·요청서·prereg·결과(캔·팩 enough, 종류 M0 .768→M1 .987)·M3 고정 코드와 frozen_m3.json(모델 npz는 팀 .gitignore로 제외, 고정 코드로 다시 만듦) (Lv3 결과 승인. 시연 경로에는 아직 연결 안 됨)',
     'feat(crushed-e3-360): 찌그러짐 E3 360 평가(M0~M3)·결과·M3 고정 코드',
     [L + 'crushed_e3_360.py', L + 'crushed_e3_360_freeze_m3.py', L + 'tests/test_crushed_e3_360.py',
      L + 'CRUSHED_E3_360_REQUEST_20261210.md', 'artifacts/crushed_e3_360/RESULTS.md',
      'artifacts/crushed_e3_360/prereg.json', 'artifacts/crushed_e3_360/results.json',
      'artifacts/crushed_e3_360/preds.jsonl', 'artifacts/crushed_e3_360/frozen_m3.json',
      'artifacts/crushed_e3_360/extract_new.json',
      'artifacts/crushed_e3_360/extract_new.log', 'artifacts/crushed_e3_360/run.log']),
    ('capture-360',
     '찌그러짐 촬영 640×360 Pi 묶음(launch 2·시작 스크립트·check_cam_360·설치 스크립트·SHA256SUMS)·시험·요청서·명령서 (Lv3 CAPTURE-360-01 승인)',
     'feat(capture-360): D435 640×360·깊이 424×240 촬영 launch·카메라 설정 검사·Pi 설치 스크립트·360 촬영 명령서',
     [L + 'capture360/SHA256SUMS', L + 'capture360/capture_robot_360.launch.py', L + 'capture360/check_cam_360.py',
      L + 'capture360/check_launch_args_pc.log', L + 'capture360/check_launch_args_pc.py',
      L + 'capture360/install_capture360_to_pi.sh', L + 'capture360/pi_capture_360.launch.py',
      L + 'capture360/start_capture_360.sh', L + 'capture360/test_capture360.py',
      L + 'CAPTURE360_REQUEST_20261209.md', L + 'CRUSHED_CAPTURE_COMMANDS_360.md',
      'artifacts/capture360_prep/check_launch_args_pc.log', 'artifacts/capture360_prep/test_capture360.log',
      'artifacts/capture360_prep/test_crushed_index_v3_360.log']),
    ('dataset-rec',
     '팀 규격 녹화·보정·기준 사진 도구 9개와 구현 보고서·시험 로그 (Lv3 조건부 승인, 코드·모의만, 실물 녹화 0). 시험 bag 제외',
     'feat(dataset-rec): 팀 규격 rosbag 녹화기(--fps 15|30)·체커보드 보정·기준 자리 사진 비교와 모의 시험',
     [L + 'dataset_rec_v1/spec.py', L + 'dataset_rec_v1/ros_io.py', L + 'dataset_rec_v1/rec_bag.py',
      L + 'dataset_rec_v1/calib_board.py', L + 'dataset_rec_v1/ref_check.py', L + 'dataset_rec_v1/fake_pub.py',
      L + 'dataset_rec_v1/synth.py', L + 'dataset_rec_v1/test_dataset_rec.py', L + 'dataset_rec_v1/README.md',
      L + 'DATASET_REC_V1_REPORT_20261210.md', 'artifacts/dataset_rec_v1/test_runs/test_full.log']),
    ('vla-v0',
     'VLA V0(SmolVLM2-500M 고정 특징 + PCA·ridge 머리) 다가가기 도구·시험·prereg 초안·요청서·holdout 1회 결과(wz는 기준선보다 나음, vx는 상수와 같음, grip은 상수보다 못함, is_done 평가 불가) (Lv3 결과 승인). 라벨 jsonl 14 MB 제외',
     'feat(vla-v0): SmolVLM2 고정 특징+PCA·ridge 다가가기 V0와 holdout 1회 결과',
     [L + 'vla_v0_approach.py', L + 'tests/test_vla_v0_approach.py', L + 'VLA_V0_PREREG_DRAFT_20261210.md',
      L + 'VLA_APPROACH_GRIP_V0_REQUEST.md', 'artifacts/vla_v0/RESULTS.md', 'artifacts/vla_v0/prereg.json',
      'artifacts/vla_v0/results.json', 'artifacts/vla_v0/label_summary.json', 'artifacts/vla_v0/extract.json',
      'artifacts/vla_v0/prereg_v0_crashed_ede418d7.json', 'artifacts/vla_v0/crashed2/prereg.json']),
    ('fold-smooth',
     '접기 FCL 계산 5개(브래킷 상자 포함)와 결과·smooth {smooth}(fold_stop·--min-start-v·멈춤 잠금 제거, 12-10 밤 Pi 설치, 접기 금지 해제·첫 fold_stop은 사람이 보며)·그리퍼 닫힘 끝 hotfix 사본·시험',
     'feat(fold-smooth): 접기 경로 FCL(브래킷 상자)·fold_stop·시작 전압 인자·멈춤 잠금 제거 (smooth {smooth})',
     [L + 'urdf20261210_fold_fcl.py', L + 'urdf20261210_fold_rev_fcl.py', L + 'urdf20261210_fold_rev_fcl_bracket.py',
      L + 'urdf20261210_fold_stop_overshoot.py', L + 'urdf20261210_fold_stop_pull_fcl.py',
      L + 'FOLD_A7_REQUEST_20261210.md', L + 'FOLD_A7_STOP_IMPL_20261210.md', L + 'FOLD_STOP_smooth_*.diff',
      L + 'SMOOTH_GRIP_CLOSED_END_*.diff', D + 'pi/smooth_arm_move.py',
      D + 'tests/test_fold_stop.py', D + 'tests/test_fold_stop.log', D + 'tests/test_smooth_grip_ends.py',
      D + 'tests/test_smooth_grip_ends_*.log', D + 'tests/test_smooth_min_start_v.py',
      D + 'tests/test_smooth_servo_model.log',
      'artifacts/urdf20261210_fold_*/result.json', 'artifacts/smooth_grip_hotfix_20261210/*',
      D + 'pi/install_smooth_fold_to_pi.sh', D + 'tests/test_fold_stop_f58891af.log',
      D + 'tests/test_*_250a0110.log', L + 'SMOOTH_NOBATT_*.diff', D + 'tests/test_smooth_no_battery_check.py']),
    ('plans-20261210',
     '계획·요청 문서(코드 없음): 남은 작업·수거함 태그 요청서·찌그러짐 M3 연결 설계(Lv3 조건부 승인)·VLA V1 prereg 초안 v1(Lv3 범위 승인)·v2(사용자 확인 대기)',
     'docs(plans): 12-10 남은 작업·수거함 태그 요청서·찌그러짐 M3 연결 설계·VLA V1 prereg 초안',
     [L + 'REMAINING_WORK_20261210.md', L + 'BIN_TAG_B2B_REQUEST_20261210.md',
      L + 'CRUSHED_M3_WIRE_DESIGN_20261210.md', L + 'VLA_V1_TEAM_PREREG_DRAFT_20261210.md',
      L + 'VLA_V1_TEAM_PREREG_DRAFT_v2_20261210.md', L + 'MODE_SPLIT_DESIGN_20261210.md',
      L + 'TRASH_GRASP_DESIGN_20261210.md', L + 'CRUSHED_GRASP_DESIGN_20261210.md']),
    ('vla-trash-1210',
     'VLA V1 팀 규격 prereg v3(MODE-SPLIT 반영, Lv3 승인·prereg d18272e2 고정, 자료 모이면 fit)·찌그러진/누운 물품 잡기 O1 모양 재기(원주 사진, Lv3 승인)·O2 잡기 기하 계산(prereg 5bf4377c, 명목 창, Lv3 결과 수용)·O3 누운 물품 다시 재기·잡기 규칙(pi/lying_grasp.py, 가짜 시험, search_spin 연결 전)·여러 물품 미션 v2 설계 초안',
     'feat(vla-trash): VLA V1 prereg v3·vla_v1_team, 쓰레기 잡기 O1 모양 재기·O2 잡기 기하 계산·O3 누운 물품 규칙, 미션 v2 설계 초안',
     [L + 'vla_v1_team.py', L + 'tests/test_vla_v1_team.py', L + 'VLA_V1_TEAM_PREREG_v3_20261210.md', 'artifacts/vla_v1_team/prereg.json',
      L + 'trash_shape_o1.py', L + 'tests/test_trash_shape_o1.py', L + 'TRASH_GRASP_O1_REPORT_20261210.md',
      'artifacts/trash_shape_o1/*', 'artifacts/trash_shape_o1_v2/*',
      L + 'trash_grasp_o2_v1.py', L + 'tests/test_trash_grasp_o2_v1.py', 'artifacts/trash_grasp_o2_v1/*',
      L + 'MISSION_RUN_V2_DESIGN_20261210.md', D + 'pi/lying_grasp.py', D + 'tests/test_lying_grasp.py']),
    ('m3-model',
     '찌그러짐 M3 판정 모델: 머리 npz(227 KB, 원본)·ONNX 2개(rev·auto, 팀 방식 opset 17, npz와 968행 argmax 전부 같음)·내보내기·확인 코드 (Lv3 승인). 특징 추출은 SmolVLM2-500M rev 4cde9d20(HF에서 받음)',
     'feat(m3-model): 찌그러짐 M3 판정 머리 npz·ONNX(rev·auto)와 내보내기·대조 코드',
     ['artifacts/crushed_e3_360/frozen_ridge_m3.npz', 'artifacts/crushed_e3_360/onnx/*', L + 'export_m3_onnx.py']),
    ('pi-runtime',
     'Pi 실행 묶음(clone만으로 다른 Pi에 깔 수 있게): 12-10 19:30 Pi 사본(p3_capture_runtime_v13l·p3_demo_search·r6 frames v3 overlay 소스, 메시 제외·SHA 목록)·팔 드라이버 overlay v2t 소스와 Pi 빌드 스크립트·그리퍼 A표·gripper_map·d435_intrinsics·펴기·설치·당기기 스크립트·PC 원본 모듈·clone 설치 안내 CLONE_SETUP.md',
     'feat(pi-runtime): Pi 실행 사본·드라이버 overlay v2t 소스·그리퍼 표·설치 스크립트·clone 설치 안내',
     ['artifacts/pi_runtime_snapshot_20261210/**/*', 'artifacts/r6_capture_overlay_v2t/src/**/*',
      'artifacts/r6_capture_overlay_v2t/pi/*', 'artifacts/r6_capture_overlay_v2t/build.sh',
      'artifacts/r6_capture_overlay_v2t/src_SHA256SUMS', 'artifacts/r6_capture_overlay_v2t/pi_p0p4_v2t.log',
      D + 'pi/gripper_tip_table_v1.json', D + 'pi/gripper_map.py', D + 'pi/d435_intrinsics.py',
      D + 'pi/unfold_only.sh', D + 'pi/unfold_only_capture.sh', D + 'pi/install_to_pi.sh', D + 'pi/install_meas_to_pi.sh',
      D + 'pi/pull_photos.sh', D + 'pi/pull_meas_reports.sh', D + 'pi/drive_mode_evidence.py',
      L + 'orbit_auto_roi.py', L + 'camera_scale.py', L + 'orbit_simple_v2.py', L + 'orbit_simple_ctl.py', L + 'arm_ik.py',
      'lessons/13-react/team_repo_20261210b/CLONE_SETUP.md', GITIGNORE_SRC, 'lessons/13-react/team_repo_20261210b/make_cmds.py']),
]


def sha(p):
    h = hashlib.sha256()
    with open(p, 'rb') as f:
        for b in iter(lambda: f.read(1 << 20), b''):
            h.update(b)
    return h.hexdigest()


def expand(pats):
    out = []
    for pat in pats:
        hits = sorted(glob.glob(os.path.join(REPO, pat), recursive=True))
        hits = [h for h in hits if os.path.isfile(h)]
        if not hits:
            sys.exit('없음: ' + pat)
        for h in hits:
            rel = os.path.relpath(h, REPO)
            ext = os.path.splitext(rel)[1].lower()
            if ' ' in rel or '__pycache__' in rel:
                continue
            if ext in SKIP_EXT and not (ext == '.urdf' and rel.startswith(URDF_OK)):
                continue
            if os.path.getsize(h) > MAX:
                continue
            if rel not in out:
                out.append(rel)
    return out


def main():
    seen = {}
    rows = []
    short = {}
    for name, desc, msg, pats in BUNDLES:
        files = expand(pats)
        for f in files:
            if f in seen:
                sys.exit('두 묶음에 같은 파일: %s (%s, %s)' % (f, seen[f], name))
            seen[f] = name
        if name not in HOLD:
            lines = ['%s  %s\n' % (sha(os.path.join(REPO, f)), f) for f in files]
            with open(os.path.join(OUT, name + '.sha256'), 'w') as fh:
                fh.writelines(lines)
        rows.append((name, desc, msg, files))
    for key, rel in (('search_spin', D + 'pi/search_spin.py'), ('nav_seen', D + 'pi/nav_seen.py'),
                     ('auto_teach', D + 'pi/auto_teach.py'), ('bin_tags', D + 'pi/bin_tags.json'),
                     ('install', D + 'pi/install_grip_table_to_pi.sh'), ('smooth', D + 'pi/smooth_arm_move.py')):
        short[key] = sha(os.path.join(REPO, rel))[:8]
    write_script(rows, short)
    write_doc(rows, short)
    total = sum(len(r[3]) for r in rows)
    print('묶음 %d개, 파일 %d개 → %s' % (len(rows), total, os.path.relpath(DOC, REPO)))
    for name, _, _, files in rows:
        print('  %-18s %3d' % (name, len(files)))


def secret_scan(rows):
    """올릴 파일 전체에서 비밀값 모양 찾기(Lv3 ④). 정규식(소문자로 바꾼 글자에), 변수 이름 token 같은 것은 안 걸리게."""
    import re
    rx = [re.compile(p) for p in SECRET_PAT]
    hits = []
    for _, _, _, files in rows:
        for f in files:
            if f.endswith('team_repo_20261210b/make_cmds.py'):
                continue   # 검사 정규식 자체가 걸리므로 생성기 파일은 뺀다
            low = open(os.path.join(REPO, f), 'rb').read().decode('utf-8', 'ignore').lower()
            for r in rx:
                for m in r.finditer(low):
                    hits.append((f, r.pattern, low[max(0, m.start() - 30):m.end() + 30].replace('\n', ' ')))
    return hits


def write_script(rows, short):
    """커밋 14개를 차례로 쌓는 스크립트(push 안 함). 실패하면 그 자리에서 멈춘다."""
    import shlex
    gsha = sha(os.path.join(REPO, GITIGNORE_SRC))
    s = ['#!/bin/bash',
         '# make_cmds.py가 만든다. 팀 저장소 feature/on_ros2_ws에 커밋 %d개를 쌓는다. push는 하지 않는다(사용자가 따로).' % (len(rows) + 1),
         '# 실패(SHA 다름·안 올린 변경·?? 파일)하면 그 자리에서 멈춘다. 이미 올린 묶음은 "바뀐 것 없음"으로 건너뛴다.',
         '# 12-10 밤 늦게: 바뀐 파일 이름은 head로 먼저 자른 뒤 basename(전에는 head가 먼저 닫혀 xargs 13 시그널 경고가 찍힘, 동작은 같음)',
         '# 12-10 밤: LC_ALL=C를 전체에 걸면 git log의 한글이 <EC><8B>처럼 깨져 보여 sha256sum에만 건다(한국어 locale의 "실패" 대신 FAILED)',
         'T=${T:-$HOME/git/team/Lv3_M-O_Assignment}; W=$HOME/waffle-mpx-lyrical; LD=$W/lessons/13-react/team_repo_20261210b',
         'stop() { echo "멈춤: $*"; exit 1; }',
         'cd "$T" || stop "팀 저장소 없음 $T"',
         'git switch feature/on_ros2_ws || stop "브랜치 바꾸기 실패"',
         'git pull --ff-only || stop "pull 실패"',
         '[ -z "$(git status --porcelain --untracked-files=no)" ] || stop "팀 저장소에 커밋 안 된 변경이 있음(git status 확인)"',
         'one() {  # $1 묶음 이름, $2 커밋 메시지',
         '  local L=$LD/$1.sha256 F',
         '  echo "== $1"',
         '  (cd "$W" && LC_ALL=C sha256sum -c --quiet "$L") || stop "$1: waffle 쪽 SHA 다름(Claude에게 make_cmds.py 다시 돌려 달라고)"',
         '  F=$(awk \'{print $2}\' "$L")',
         '  (cd "$W" && cp --parents $F "$T/on_ros2_ws/src/") || stop "$1: 복사 실패"',
         '  (cd "$T/on_ros2_ws/src" && LC_ALL=C sha256sum -c --quiet "$L") || stop "$1: 팀 쪽 SHA 다름"',
         '  git add $(printf "on_ros2_ws/src/%s " $F) || stop "$1: git add 실패"',
         '  git status --porcelain | grep -q "^??" && stop "$1: 추적 안 되는 파일(??)이 남음"',
         '  local M="$2"',
         '  local P="${2%%:*}:"',
         '  if git --no-pager log --format=%s | cut -c1-${#P} | grep -qxF -- "$P"; then M="chore($1): 앞서 올린 묶음의 바뀐 파일 갱신 — $(git diff --cached --name-only | head -3 | xargs -r -n1 basename | paste -sd, -)"; fi',
         '  if git diff --cached --quiet; then echo "   바뀐 것 없음 — 건너뜀"; else git commit -q -m "$M" || stop "$1: 커밋 실패"; echo "   커밋 $(git diff --name-only HEAD~1 HEAD | wc -l)개 파일: $M"; fi',
         '}',
         'echo "== .gitignore"',
         'echo "%s  %s" | (cd "$W" && LC_ALL=C sha256sum -c --quiet) || stop ".gitignore 새 판 SHA 다름"' % (gsha, GITIGNORE_SRC),
         'cp "$W/%s" "$T/on_ros2_ws/src/.gitignore"' % GITIGNORE_SRC,
         'git add on_ros2_ws/src/.gitignore',
         'if git diff --cached --quiet; then echo "   바뀐 것 없음 — 건너뜀"; else git commit -q -m %s || stop ".gitignore 커밋 실패"; fi'
         % shlex.quote('chore(on_ros2_ws): .gitignore에서 *.npz·*.npy 차단 제거(큰 파일은 올리기 명령의 1 MiB 상한으로 거름)')]
    for name, desc, msg, files in rows:
        if name in HOLD:
            s.append('echo %s' % shlex.quote('== %s: 보류 — %s' % (name, HOLD[name])))
            continue
        s.append('one %s %s' % (name, shlex.quote(msg.format(**short))))
    s += ['echo "== 확인: on_ros2_ws 밖 변경(없어야 함)"',
          'git diff --name-only origin/feature/on_ros2_ws..HEAD | grep -v "^on_ros2_ws/" && stop "on_ros2_ws 밖이 바뀜"',
          'echo "== 아직 push 안 한 커밋 $(git log --oneline origin/feature/on_ros2_ws..HEAD | wc -l)개(바뀐 묶음 수만큼. 앞선 판은 push됨, 12-10 밤 늦게 origin 3bb91a5)"',
          'git --no-pager log --oneline origin/feature/on_ros2_ws..HEAD',
          'echo "끝. push는: cd $T && git push origin feature/on_ros2_ws"']
    path = os.path.join(OUT, 'commit_all.sh')
    with open(path, 'w') as fh:
        fh.write('\n'.join(s) + '\n')
    os.chmod(path, 0o755)


def write_doc(rows, short):
    T = '~/git/team/Lv3_M-O_Assignment'
    W = '~/waffle-mpx-lyrical'
    LD = W + '/lessons/13-react/team_repo_20261210b'
    B = 'feature/on_ros2_ws'
    hits = secret_scan(rows)
    n = sum(len(r[3]) for r in rows)
    o = []
    o.append('# 팀 저장소 올리기 명령 (2026-12-10 밤 늦게 판) — push는 사용자\n\n')
    o.append('- 이 파일은 `make_cmds.py`가 만든다. 앞선 판(기능 브랜치 12개, 7952f7ef)과 `TEAM_REPO_GIT_20261210.md`는 쓰지 않는다.\n')
    o.append('- **사용자 12-10 밤 늦게: "내 브랜치를 기준으로" clone만 해도 돌아야 한다.** 그래서 기능 브랜치를 만들지 않고, **`%s` 하나에 작업별 커밋을 차례로 쌓는다**(%d묶음 = 커밋 %d개 + .gitignore 커밋 1개, 파일 %d개).\n' % (B, len(rows), len(rows), n))
    o.append('- 올릴 파일과 SHA는 `lessons/13-react/team_repo_20261210b/<묶음>.sha256`에 있다. 복사 **전**(waffle 쪽)과 **후**(팀 쪽) 두 번 `sha256sum -c`로 확인한다.\n')
    o.append('- 올리지 않는 것: 사진(jpg·png)·촬영 폴더·zip, 1 MiB 넘는 파일(큰 특징 npz·npy, FCL 결과 7.9 MB, 라벨 jsonl 14 MB 등), 기록용 URDF 사본(Pi 실행용 r6.urdf는 올림), Pi 메시 stl(기본 저장소와 SHA 같음), `.claude/`, `ref/`, 시험 bag.\n')
    o.append('- **하나라도 실패하면**(`FAILED`·`없음`·`??` 줄·push 거부) 멈추고 출력을 알려 준다. 다른 세션이 파일을 고치면 SHA가 달라 실패한다 → Claude가 `make_cmds.py`를 다시 돌린다.\n')
    o.append('- 앞서 push한 기능 브랜치(12-09의 5개 등)는 그대로 둔다. 그 파일들의 지금 판도 아래 묶음에 들어 있다.\n')
    o.append('- 비밀값 검사(키·토큰·비밀번호 모양 %d가지, 올릴 파일 %d개 전부): **%s**\n\n' % (len(SECRET_PAT), n, '걸린 것 없음' if not hits else '%d곳 — 아래 참고' % len(hits)))
    if hits:
        for f, pat, ctx in hits[:20]:
            o.append('  - `%s` [%s] …%s…\n' % (f, pat, ctx))
        o.append('\n')
    o.append('기록 시점 주요 SHA: search_spin %s · nav_seen %s · auto_teach %s · bin_tags %s · install_grip_table_to_pi.sh %s · smooth_arm_move %s.\n\n'
             % (short['search_spin'], short['nav_seen'], short['auto_teach'], short['bin_tags'], short['install'], short['smooth']))
    o.append('## 한 번에 하기 (권장)\n')
    o.append('아래 0~%d단계(push 빼고)를 `commit_all.sh`가 차례로 한다. 실패하면 그 자리에서 멈추고 이유를 찍는다. push는 하지 않는다.\n' % (len(rows) + 1))
    o.append('```bash\nbash %s/commit_all.sh\n```\n' % LD)
    o.append('- 앞선 판의 커밋은 모두 push됐다(12-10 밤 늦게 origin `3bb91a5`). 그 뒤 바뀐 묶음만 새 커밋이 생기고(앞서 올린 묶음이면 제목이 "갱신"), 나머지는 "바뀐 것 없음 — 건너뜀"이다. 마지막에 `아직 push 안 한 커밋 N개`와 목록이 나오면 정상이다. 그다음 push:\n')
    for hn, hw in HOLD.items():
        o.append('- **보류: `%s`** — %s. 이번 실행에서는 건너뛴다.\n' % (hn, hw))
    o.append('```bash\ncd %s && git push origin %s\n```\n' % (T, B))
    o.append('- 그 뒤 맨 아래 "clone 실행 확인"을 하면 된다. 아래는 같은 일을 단계별로 손으로 하는 방법이다.\n\n')
    o.append('## 0. 시작 (한 번)\n')
    o.append('```bash\ncd %s && git switch %s && git pull --ff-only && git status --short\n```\n' % (T, B))
    o.append('- `git status --short`에 아무것도 안 나와야 한다.\n\n')
    o.append('## 1. .gitignore에서 *.npz·*.npy 줄 빼기\n')
    o.append('사용자: "굳이 막을이유없으면 막지마." 큰 파일은 1 MiB 상한이 막는다.\n')
    gsha = sha(os.path.join(REPO, GITIGNORE_SRC))
    o.append('```bash\ncd %s && echo "%s  %s" | sha256sum -c --quiet && cp %s %s/on_ros2_ws/src/.gitignore && cd %s && git diff --stat && git add on_ros2_ws/src/.gitignore && git commit -m "chore(on_ros2_ws): .gitignore에서 *.npz·*.npy 차단 제거(큰 파일은 올리기 명령의 1 MiB 상한으로 거름)"\n```\n'
             % (W, gsha, GITIGNORE_SRC, GITIGNORE_SRC, T, T))
    o.append('- `git diff --stat`에 `.gitignore | 2 --`가 나와야 한다.\n\n')
    for i, (name, desc, msg, files) in enumerate(rows, 2):
        o.append('## %d. %s\n' % (i, name))
        if name in HOLD:
            o.append('**보류** — %s.\n\n' % HOLD[name])
            continue
        o.append('올리는 것: %s. 파일 %d개.\n' % (desc.format(**short), len(files)))
        o.append('```bash\nL=%s/%s.sha256 && cd %s && sha256sum -c --quiet $L && F=$(awk \'{print $2}\' $L) && cp --parents $F %s/on_ros2_ws/src/ && cd %s/on_ros2_ws/src && sha256sum -c --quiet $L && cd %s && git add $(printf "on_ros2_ws/src/%%s " $F) && git status --short | grep -c . && git status --short | grep "??"\n```\n'
                 % (LD, name, W, T, T, T))
        o.append('- `FAILED` 없이 숫자 하나(바뀐 파일 수, %d 이하)만 나오고 `??` 줄이 없어야 한다(마지막 grep이 아무것도 못 찾아 종료 코드 1인 것은 정상).\n' % len(files))
        o.append('```bash\ncd %s && git commit -m "%s"\n```\n\n' % (T, msg.format(**short)))
    k = len(rows) + 2
    o.append('## %d. 확인 뒤 push (한 번)\n' % k)
    o.append('`on_ros2_ws/` 밖이 바뀌지 않았는지 보고 push한다. 첫 줄은 아무것도 안 나와야 한다.\n')
    o.append('```bash\ncd %s && git diff --name-only origin/%s..HEAD | grep -v \'^on_ros2_ws/\' ; git log --oneline origin/%s..HEAD | wc -l\n```\n' % (T, B, B))
    o.append('- 두 번째 숫자는 %d(이번 판 커밋 수)여야 한다.\n' % len([r for r in rows if r[0] not in HOLD]))
    o.append('```bash\ncd %s && git push origin %s\n```\n\n' % (T, B))
    o.append('## %d. clone 실행 확인 (push 뒤, 새 폴더에 clone)\n' % (k + 1))
    o.append('다른 PC처럼 새로 clone해서, 올린 파일이 그대로인지(sha256sum -c)와 코드가 저장소 위치와 상관없이 도는지(시험 5개) 본다. test_fold_stop은 1 MiB 넘는 FCL 결과(기록)를 읽는 항목 1개가 있어 clone에서는 그 1개가 실패하므로 넣지 않았다.\n')
    o.append('```bash\nrm -rf /tmp/clonecheck && git clone -q -b %s git@github.com:visualkhh/Lv3_M-O_Assignment.git /tmp/clonecheck && cd /tmp/clonecheck/on_ros2_ws/src && for L in %s/*.sha256; do sha256sum -c --quiet $L || echo "실패 $L"; done; echo SHA확인끝\n```\n' % (B, LD))
    o.append('```bash\ncd /tmp/clonecheck/on_ros2_ws/src && python3 -m compileall -q lessons artifacts/pi_runtime_snapshot_20261210 > /tmp/clonecheck_compile.log 2>&1; echo compile=$?; D=lessons/13-react/demo_nav_pick_test_20261207; python3 $D/tests/test_smooth_grip_ends.py $D/pi/smooth_arm_move.py | tail -1; python3 $D/tests/test_auto_teach.py | tail -1; python3 $D/tests/test_teach_phases.py | tail -1; python3 $D/tests/test_search_spin_logic.py | tail -1; ~/IsaacLab/.venv/bin/python lessons/13-react/export_m3_onnx.py | tail -1\n```\n')
    o.append('- compile=0, 시험 5개가 모두 통과(6/6 passed·ALL PASS·모두 argmax 같음)여야 한다. 이 PC에서 Claude가 같은 확인을 모의 clone으로 먼저 돌렸다(결과는 STATUS).\n\n')
    o.append('## 참고\n')
    o.append('- 다른 Pi·PC에 까는 순서는 `lessons/13-react/team_repo_20261210b/CLONE_SETUP.md`(pi-runtime 묶음에 들어 있음).\n')
    o.append('- 같은 파일이 두 묶음에 들어가지 않게 생성기가 검사한다.\n')
    with open(DOC, 'w') as fh:
        fh.write(''.join(o))


if __name__ == '__main__':
    main()
