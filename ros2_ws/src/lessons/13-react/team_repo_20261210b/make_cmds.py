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
URDF_OK = ('artifacts/pi_runtime_snapshot_20261210/',   # Pi 실행에 쓰는 r6.urdf 사본은 올림(다른 URDF 사본은 기록이라 제외)
           'artifacts/r6_nominal_v1/robot.urdf')   # 12-10 밤 늦게: FK·FCL 코드 여럿(base_motion_gate·test_wall_split 등)이 읽는 명목 모형이라 올림
HOLD = {}   # 12-10 밤 늦게: 「VLA 261210 1」이 search_spin을 놓음(끝 87db2d26, nav_seen fcdedd09)
# 12-10 밤 늦게(「VLA 261210 4」): 시험 자료 그림(tests/data의 깊이 png, 40~65 KB)은 시험이 읽으므로 올린다.
DATA_OK = ('lessons/13-react/demo_nav_pick_test_20261207/tests/data/',)
# YOLO-ITEM-01 채택 가중치(5.5 MB, SHA 826d588a)는 PC 노드 실행에 필요해 1 MiB 상한의 예외로 올린다
#   (사용자 12-10 밤 늦게: clone만으로 돌게 "모델…을 모두 넣는다"). best.onnx·last.pt는 쓰지 않아 뺀다.
SIZE_OK = ('artifacts/yolo_item_v1/train/weights/best.pt',)
# 철회한 판(Lv3 승인 전 O4 후보 336926b2)은 glob에 걸려도 올리지 않는다.
WITHDRAWN = {'lessons/13-react/SEARCH_SPIN_O4_86160748_to_336926b2.diff'}
# TRASH-GRASP O4(「VLA 261210 3」): Lv3 설치 승인. 공유 search_spin에 O4가 얹히면(lying_pick import) 묶음을 연다.
#   12-10 밤 늦게 Lv3: 기준판은 ALIGN-TRY 867247af 위에 O4를 합친 28d14f5c(그 위에 CONFIRM-EARLY·STANDING-FACE가 더 얹힘) → SHA 고정 대신 표시 문자열로.
O4_MARK = 'import lying_pick'
# 12-11(「VLA 261210 4」): 최종 search_spin 05dfc64d(867247af→28d14f5c→4cf28a62→01aaf143→05dfc64d, Lv3 설치 승인).
#   공유 pi/search_spin.py가 이 판이 아니면 search-spin 묶음을 보류한다(사용자: "설치하고 한번에 push").
#   설치 때 「VLA 261210 1」이 공유 tests/에 넣는 시험(INSTALL_FILES_05dfc64d.txt)은 설치 뒤에만 있으므로 그때 묶음에 붙인다.
# 12-11 아침: 1이 R3-FIX-01(near_closer 지역 r3 한 줄, Lv3 승인)로 2fa89042를 설치 → 이 판으로. 새 시험 test_no_undefined.
# 12-11 오전: 1이 HELD-LIFT-01(Lv3 승인)로 6bdd5f61 설치 → 이 판으로. 새 시험 test_held_lift·replay_cases.json.
# 12-11 오전: 3 O4-STRAIGHT(edec92a1)+1 LIDAR-CLUSTER로 38f15d72 설치(Lv3 승인) → 이 판으로. 새 시험 test_lidar_cluster·test_o4_straight·test_bin_deliver·test_block_reloc.
# 12-11 오전: 1 THIN-NEAR(65284c71)+3 O4-FRESH-01로 d5056462 설치(Lv3 승인, 11:06) → 이 판으로. 새 시험 test_o4_fresh·test_thin_near.
# 12-11 오전: 3 O4-NEAR-01(patch_near)로 b34d9c00 설치(Lv3 승인, 11:20) → 이 판으로. 새 시험 test_o4_near.
# 12-11 낮: 4 FRONT-FRAC-01(patch_frontfrac a61509db)로 75cd37fe 설치(Lv3 승인, 11:50) → 이 판으로. 새 시험 test_front_frac(재생 json 4개 같이), test_bin_deliver 71e71d8a.
# 12-11 낮: 2 FAR-LOOK-01(d75a72ab, 12:06)·1 BIN-RELOC-02(2b1ffe27, 12:10) 설치(Lv3 승인) → 이 판으로. 새 시험 test_far_look·test_cut_look·test_bin_reloc2·test_bin_reloc2_e2e.
# 12-11 낮: 4 SEEN-MOVE-01(bc5148fa, 처음 보기 전진 카메라 낮은 장애물 띠) 설치(Lv3 승인) → 이 판으로. 새 시험 test_seen_move.
# 12-11 오후: 4 ROAM-SEARCH-01 (a)(17a65a71 + 새 pi/roam_mem.py 26f7d5fa, 기억 표 --mem일 때만) 설치(Lv3 Q1~Q3·MISSION-SHA-17A6 승인, 15:17) → 이 판으로. 새 시험 test_roam(test_sensor_wait·test_bin_reloc2 갱신).
# 12-11 오후 2: 2 SEARCH-DIR-01(1c6bc567 = 17a65a71 + 찾기 회전 방향 --search-dir, 기본 left) Pi 설치(Lv3 승인) → 이 판으로. 새 시험 test_search_dir, auto_teach 8b1b3062.
# 12-11 16시: 3 J1-ENTRY-01(7bf135f7, pi/lying_j1.py) → 4 ROAM-SEARCH-02(d18e124a, roam_mem d8a6e0d0) Pi 설치(Lv3 승인) → 이 판으로. 새 시험 test_lying_j1·test_lying_j1_hook·test_roam2.
FINAL_SS8 = 'd18e124a'
FINAL_TESTS = ['lessons/13-react/demo_nav_pick_test_20261207/tests/' + t for t in (
    'test_turn_side.py', 'test_near_closer.py', 'test_sensor_wait.py', 'test_timeout_rc.py', 'test_bintags_prov.py',
    'test_carry_detour.py', 'test_guard.py', 'test_confirm_early.py', 'test_approach_lowobs.py', 'test_crushed_standing.py',
    'test_no_undefined.py', 'test_held_lift.py', 'replay_cases.json', 'test_lidar_cluster.py', 'test_o4_straight.py',
    'test_bin_deliver.py', 'test_block_reloc.py', 'test_o4_fresh.py', 'test_thin_near.py', 'test_o4_near.py',
    'test_front_frac.py', 'test_far_look.py', 'test_cut_look.py', 'test_bin_reloc2.py', 'test_bin_reloc2_e2e.py', 'test_seen_move.py', 'test_roam.py', 'test_search_dir.py', 'test_lying_j1.py', 'test_lying_j1_hook.py', 'test_roam2.py')]
# 12-11 16시 반: 2(사용자 지시)가 팀 저장소 on_ros2_ws/src → ros2_ws/src로 옮김(옛 ros2_ws/src 팀 패키지 삭제, push 9cd4ad0). 대상 경로를 ros2_ws/src로 바꿈. 브랜치 이름 feature/on_ros2_ws는 그대로.
# 12-11 17시: 팀이 feature/on_ros2_ws를 main에 merge(PR #1, 81de267). 사용자 "지금 그냥 main에 올리자" → 대상 브랜치를 main으로 바꿈(push는 사용자).
GITIGNORE_SRC = 'lessons/13-react/team_repo_20261210b/on_ros2_ws_src.gitignore'   # 팀 ros2_ws/src/.gitignore 새 판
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
     '집기·수거함 넣기 실행 묶음: search_spin {search_spin}(TEACH-V2 단계 기록·SNAPHOME 처짐 누적 수정·CUTLOOK 잘린 물품 확인·BIN-NEAR-FIT·속도 2배·원위치(BIN-RESET·RESET-02)·벽 앞 덩어리 나누기·episode 필드·콜라 색 확인·벽에 붙은 수거함 맞춤(BIN-WALL-FIT)·YOLO 물품 확인(--yolo, 기본 꺼짐)·정렬점 당겨 다시 찾기(ALIGN-TRY) 포함)·nav_seen {nav_seen}·auto_teach {auto_teach}·auto_teach_pull(저장소 기준 경로)·bin_tags {bin_tags}·설치 스크립트 {install}·360 launch 생성기·yolo_check(Pi)·YOLO PC 노드(yolo_item_node·run_node.sh), 시험·시험 자료·diff·요청서·명령서, 투명 페트 설계·확인, arm_watch (모두 Lv3 승인본 — Pi 설치 여부·순서는 STATUS 맨 위)',
     'feat(search-spin): 수거함 AprilTag 식별·본 바닥 지도·라이다 정합·CPU 줄이기·자동 집기 교사·대기 정책·360 launch·처짐 누적 수정·잘린 물품 확인·수거함 가까이 맞춤·원위치·벽 앞 나누기·색 확인·벽 수거함 맞춤·YOLO 확인 (search_spin {search_spin}·nav_seen {nav_seen})',
     [D + 'pi/search_spin.py', D + 'pi/nav_seen.py', D + 'pi/auto_teach.py', D + 'pi/auto_teach_pull.py',
      D + 'pi/bin_tags.json', D + 'pi/install_grip_table_to_pi.sh', D + 'pi/make_demo_launch.py',
      D + 'pi/make_demo_launch_360.py', D + 'DEMO_TONIGHT_COMMANDS.md', D + 'llm_pick_item_test.py',
      D + 'tests/test_approach_guardmap.py', D + 'tests/test_auto_teach.py', D + 'tests/test_bin_deliver.py',
      D + 'tests/test_bin_look.py', D + 'tests/test_block_reloc.py', D + 'tests/test_carry_detour.py',
      D + 'tests/test_guard.py', D + 'tests/test_hangup_stop.py', D + 'tests/test_install_sim.py',
      D + 'tests/test_lo_replay.py', D + 'tests/test_lo_solver.py', D + 'tests/test_nav_seen.py',
      D + 'tests/test_photo_log.py', D + 'tests/test_pick360.py', D + 'tests/test_pick_measure_b1.py',
      D + 'tests/test_search_spin_logic.py', D + 'tests/test_teach_phases.py', D + 'tests/test_llm_pick_cmd.py',
      D + 'tests/test_auto_teach_pullpath.log', L + 'TEACH_V2_REQUEST_20261210.md', L + 'LLM_PICK_*.diff',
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
      L + 'BIN_RESET2_REQUEST_20261210.md', D + 'tests/data/seenmap_reset_211025.npz', D + 'tests/data/reset_211025_trail.json',
      # 12-10 밤 늦게: BIN-NEAR-FIT·BIN-WALL-FIT(「VLA 261210 1」)·YOLO-LINK(「VLA 261210 2」)
      L + 'BIN_NEAR_FIT_REQUEST_20261210.md', L + 'BIN_WALL_FIT_REQUEST_20261210.md', L + 'TEST_BIN_DELIVER_*.diff',
      D + 'tests/test_bin_wall_fit.py', D + 'tests/data/bin_wall_runs.json',
      D + 'tests/data/binonly_cokefound_*', D + 'tests/data/cokereject_*', D + 'tests/data/cokesuspect_*',
      D + 'pi/yolo_check.py', D + 'tests/test_yolo_check.py', D + 'tests/test_yolo_link.py', D + 'tests/test_yolo_link_ros.py',
      L + 'yolo_item/yolo_item_node.py', L + 'yolo_item/run_node.sh', L + 'yolo_item/test_yolo_item_node.py',
      L + 'YOLO_LINK_DESIGN_20261210.md', L + 'AUTO_TEACH_YOLO_*.diff', L + 'INSTALL_YOLO_*.diff',
      'artifacts/yolo_link_v1/sameframe_fixture_v1.json',
      # ALIGN-TRY(「VLA 261210 1」, Lv3 Q1 승인): 정렬점 .025씩 당겨 다시 찾기
      L + 'ALIGN_TRY_REQUEST_20261210.md', D + 'tests/test_align_try.py', D + 'tests/data/seenmap_20261210T222419.npz',
      # 12-11 최종 판 05dfc64d까지(CONFIRM-EARLY「2」·TURN-SIDE/NEAR-CLOSER/SENSOR-WAIT/TIMEOUT-RC/BINTAGS-PROV「1」·LOWOBS/세움 하한「2」)
      L + 'TURN_CLOSER_REQUEST_20261210.md', L + 'CONFIRM_EARLY_RESULT_20261211.md', L + 'APPROACH_LOWOBS_DESIGN_20261210.md',
      L + 'LOWOBS_CRUSHED_REQUEST_20261211.md',
      'artifacts/final_search_spin_1211/README.md', 'artifacts/final_search_spin_1211/SHA256SUMS',
      'artifacts/final_search_spin_1211/search_spin_05dfc64d.py',   # test_mission_run이 읽음(설치 전후 같은 판)
      'artifacts/turn_side_v1/*.py', 'artifacts/turn_side_v1/*.txt', 'artifacts/turn_side_v1/*.diff', 'artifacts/turn_side_v1/*.sh',
      'artifacts/confirm_early_v1/*.py', 'artifacts/confirm_early_v1/*.txt',
      # 12-11: test_confirm_early는 SS_BASE=28d14f5c(O4 기준판, Lv3 승인) 사본이 있어야 돈다 — clone만으로 돌게 넣음.
      # 같은 폴더의 336926b2(승인 전 판)·d5964a13(철회)은 넣지 않는다.
      'artifacts/trash_grasp_o4_candidate/search_spin_28d14f5c_on_867247af.py',
      'artifacts/trash_grasp_o4_candidate/regress_28d14f5c.txt',
      # 12-11 HELD-LIFT-01(6bdd5f61): 후보·패치·시험·diff(test_mission_run이 search_spin_heldlift.py를 읽음)
      'artifacts/held_lift_v1/*.py', 'artifacts/held_lift_v1/*.diff', 'artifacts/held_lift_v1/*.json', 'artifacts/held_lift_v1/*.sh',
      L + 'HELD_LIFT_REQUEST_20261211.md',
      # 12-11 O4-STRAIGHT(3)·LIDAR-CLUSTER(1) → 38f15d72(test_mission_run이 search_spin_lidarcluster_on_edec92a1.py를 읽음)
      'artifacts/o4_straight_v1/*.py', 'artifacts/o4_straight_v1/*.txt',
      'artifacts/lidar_cluster_v1/*.py', 'artifacts/lidar_cluster_v1/*.diff', 'artifacts/lidar_cluster_v1/*.sh',
      L + 'LIDAR_CLUSTER_REQUEST_20261211.md',
      # 12-11 THIN-NEAR(1)·O4-FRESH-01(3) → d5056462(test_mission_run이 o4_fresh_v1/search_spin_fresh_on_65284c71.py를 읽음)
      'artifacts/thin_near_v1/*.py', 'artifacts/thin_near_v1/*.diff', 'artifacts/thin_near_v1/*.sh',
      'artifacts/o4_fresh_v1/*.py', 'artifacts/o4_fresh_v1/*.diff', 'artifacts/o4_fresh_v1/*.sh',
      'artifacts/o4_fresh_v1/regress_d5056462/*.txt',
      L + 'THIN_NEAR_REQUEST_20261211.md',
      # 12-11 O4-NEAR-01(3) → b34d9c00(test_mission_run이 o4_near_v1/search_spin_near.py를 읽음)
      'artifacts/o4_near_v1/*.py', 'artifacts/o4_near_v1/*.diff', 'artifacts/o4_near_v1/*.json', 'artifacts/o4_near_v1/*.sh',
      'artifacts/o4_near_v1/regress_b34d9c00/*.txt',
      # 12-11 FRONT-FRAC-01(4) → 75cd37fe(test_mission_run이 front_frac_v1/search_spin_frontfrac.py를 읽음, test_front_frac이 아래 재생 json 4개를 읽음)
      'artifacts/front_frac_v1/*.py', 'artifacts/front_frac_v1/*.diff', 'artifacts/front_frac_v1/*.sh', 'artifacts/front_frac_v1/*.txt',
      'artifacts/front_frac_v1/regress_75cd37fe/*.txt',
      'artifacts/mission_run_v2/run_20261211T105913/bin*_20261211T105913.json', 'artifacts/mission_run_v2/run_20261211T112820/bin*_20261211T112820.json',
      L + 'FRONT_FRAC_REQUEST_20261211.md',
      # 12-11 FAR-LOOK-01(2) → d75a72ab, BIN-RELOC-02(1) → 2b1ffe27(test_mission_run이 bin_reloc2_v1/on_d75a72ab/search_spin_bigreloc_on_d75a72ab.py를 읽음)
      'artifacts/far_look_v1/*.py', 'artifacts/far_look_v1/*.diff', 'artifacts/far_look_v1/*.sh', 'artifacts/far_look_v1/*.txt',
      'artifacts/far_look_v1/SHA256SUMS', 'artifacts/far_look_v1/merged2/*.py', 'artifacts/far_look_v1/merged2/*.diff', 'artifacts/far_look_v1/merged2/*.txt',
      L + 'FAR_LOOK_REQUEST_20261211.md',
      'artifacts/bin_reloc2_v1/*.py', 'artifacts/bin_reloc2_v1/*.md', 'artifacts/bin_reloc2_v1/*.txt', 'artifacts/bin_reloc2_v1/*.sh',
      'artifacts/bin_reloc2_v1/on_d75a72ab/*.py', 'artifacts/bin_reloc2_v1/on_d75a72ab/*.diff', 'artifacts/bin_reloc2_v1/on_d75a72ab/*.txt',
      'artifacts/bin_reloc2_v1/seen/*.npz',
      L + 'BIN_RELOC2_REQUEST_20261211.md', L + 'BIN_RELOC2_CODE_REPORT_20261211.md',
      'artifacts/lying_teach_v1/*.py', 'artifacts/lying_teach_v1/*.txt', 'artifacts/lying_teach_v1/*.sh', 'artifacts/lying_teach_v1/SHA256SUMS',
      L + 'LYING_TEACH_REQUEST_20261211.md',
      # 12-11 SEEN-MOVE-01(4) → bc5148fa: 패치·시험·회귀·미션 후보 사본·요청서
      'artifacts/seen_move_v1/*.py', 'artifacts/seen_move_v1/*.diff', 'artifacts/seen_move_v1/*.sh', 'artifacts/seen_move_v1/*.txt',
      'artifacts/seen_move_v1/mission/*.py', L + 'SEEN_MOVE_REQUEST_20261211.md',
      # 12-11 ROAM-SEARCH-01 (a)(4) → 17a65a71 + pi/roam_mem.py: 패치·후보·설치 준비·시험(test_mission_run이 roam_v1/merged/search_spin.py·roam_v1/roam_mem.py를 읽음,
      #   test_roam이 realmap_world_v1 A/B/C 격자를 읽음)·요청서
      D + 'pi/roam_mem.py', 'artifacts/roam_v1/*.py', 'artifacts/roam_v1/*.sh', 'artifacts/roam_v1/*.diff', 'artifacts/roam_v1/*.txt',
      'artifacts/roam_v1/*.json', 'artifacts/roam_v1/*.log', 'artifacts/roam_v1/merged/*.py', 'artifacts/roam_v1/mission/*.py',
      'artifacts/roam_v1/mission/orig_before_17a6/*.py', 'artifacts/roam_v1/shared_backup/*', 'artifacts/roam_v1/tests_mod/*.py',
      'artifacts/realmap_world_v1/**/*', L + 'ROAM_A_REQUEST_20261211.md', L + 'ROAM_B_REQUEST_20261211.md',
      # 12-11 SEARCH-DIR-01(2) → 1c6bc567: 패치·후보·시험·회귀 스크립트·설치 전 사본
      'artifacts/search_dir_v1/*.py', 'artifacts/search_dir_v1/*.sh', 'artifacts/search_dir_v1/shared_backup/*',
      # 12-11 J1-ENTRY-01(3) → 7bf135f7 + pi/lying_j1.py: 패치·후보·시험·회귀·요청서
      D + 'pi/lying_j1.py', 'artifacts/lying_j1_v1/*.py', 'artifacts/lying_j1_v1/*.sh', 'artifacts/lying_j1_v1/*.diff', 'artifacts/lying_j1_v1/*.txt',
      'artifacts/lying_j1_v1/merged/*.py', 'artifacts/lying_j1_v1/tests/*', 'artifacts/lying_j1_v1/tests_mod/*.py',
      # 12-11 ROAM-SEARCH-02(4) → d18e124a + roam_mem v2: 패치·함수·시험·카메라 자료·회귀·미션 후보·설치 전 사본·보고서
      'artifacts/roam_v2/*.py', 'artifacts/roam_v2/*.txt', 'artifacts/roam_v2/*.sh', 'artifacts/roam_v2/*.json', 'artifacts/roam_v2/*.log',
      'artifacts/roam_v2/tests_mod/*.py', 'artifacts/roam_v2/shared_backup/*', 'artifacts/roam_v2/shared_before_d18e/*',
      'artifacts/roam_v2/mission/*.py', 'artifacts/roam_v2/mission_before_1c6b/*', 'artifacts/roam_v2/mission_before_d18e/*',
      L + 'ROAM_B_RESULT_20261211.md', L + 'J1_ENTRY_REQUEST_20261211.md', L + 'J1_DIAG_GRASP_REQUEST_20261211.md',
      'artifacts/approach_lowobs_v1/*.py', 'artifacts/approach_lowobs_v1/*.txt', 'artifacts/approach_lowobs_v1/*.sh',
      'artifacts/approach_lowobs_v1/cand/*.py', 'artifacts/approach_lowobs_v1/cand/*.txt',
      'artifacts/approach_lowobs_v1/cand/*.sh', 'artifacts/approach_lowobs_v1/cand/*.jsonl',
      'artifacts/crushed_candidate_v1/*.py', 'artifacts/crushed_candidate_v1/*.md', 'artifacts/crushed_candidate_v1/*.txt',
      'artifacts/crushed_candidate_v1/*.jsonl', 'artifacts/crushed_candidate_v1/*/*.py', 'artifacts/crushed_candidate_v1/*/*.txt',
      'artifacts/crushed_candidate_v1/*/*.jsonl']),
    ('trash-o4',
     '누운 물품 잡기 O4(「VLA 261210 3」, Lv3 설치 승인): search_spin `--shape measured`(기본 꺼짐) 연결 diff·lying_pick(두 단계 내리기·손가락–바닥 여유)·설치 스크립트 diff·패치 스크립트·시험·요청서·첫 실행 보고 도구. search_spin·lying_grasp·설치 스크립트 본문은 search-spin·vla-trash 묶음에 있음',
     'feat(trash-o4): 누운 물품 잡기 search_spin --shape measured 연결(기본 꺼짐)·lying_pick 두 단계 내리기',
     [D + 'pi/lying_pick.py', D + 'tests/test_lying_pick.py', D + 'tests/test_lying_hook.py', D + 'tests/lying_render.py',
      D + 'tests/test_o4_report.py', L + 'o4_first_run_report.py', L + 'trash_grasp_o4_patch.py',
      L + 'SEARCH_SPIN_O4_86160748_to_d5964a13.diff', L + 'INSTALL_O4_b48964cf_to_87349677.diff',
      L + 'TRASH_GRASP_O4_REQUEST_20261210.md', L + 'TRASH_GRASP_O4_RUN_COMMANDS_20261210.md']),
    ('standing-face',
     '세운 물품 잡는 면 맞추기 STANDING-FACE-01(「VLA 261210 4」, Lv3 Q1~Q4 승인): 설계·근거 계산(원주 자료 ±45°·±90° 옮김)·모듈 standing_face(잰 옆 폭·판정 폭·둘레 자리·흐름)·가짜 시험과 렌더·1단계 보고. search_spin 연결 전(Pi로 복사 안 됨)',
     'feat(standing-face): 세운 물품 잰 폭 판정·둘레 ±45°·±90° 자리 옮겨 다시 재기 모듈과 근거·가짜 시험(search_spin 연결 전)',
     [L + 'STANDING_FACE_DESIGN_20261210.md', L + 'STANDING_FACE_IMPL_20261210.md', L + 'standing_reloc_check.py',
      'artifacts/standing_reloc_check_v1/result.json', D + 'pi/standing_face.py', D + 'tests/test_standing_face.py',
      D + 'tests/standing_render.py']),
    ('yolo-item',
     'YOLO-ITEM-01 물품 종류 인식(「VLA 261210 2」, Lv3 채택): 자료 만들기·학습·평가 코드와 시험, 계획서, 고정·결과·τ·라벨 목록, 채택 가중치 best.pt(5.5 MB, 1 MiB 상한 예외 — PC 노드 실행에 필요). 학습 사진 dataset(575 MB)·확인 그림 jpg 제외',
     'feat(yolo-item): 물품 종류 YOLO 학습·평가 코드와 채택 가중치(best 826d588a, τ .62)',
     [L + 'yolo_item/yolo_item_data.py', L + 'yolo_item/train_yolo_item.py', L + 'yolo_item/yolo_item_eval.py',
      L + 'yolo_item/run_train.sh', L + 'yolo_item/run_eval.sh', L + 'yolo_item/test_yolo_item_data.py',
      L + 'yolo_item/test_yolo_item_eval.py', L + 'YOLO_ITEM_PLAN_20261210.md',
      'artifacts/yolo_item_v1/*.json', 'artifacts/yolo_item_v1/*.jsonl', 'artifacts/yolo_item_v1/*.md',
      'artifacts/yolo_item_v1/*.txt', 'artifacts/yolo_item_v1/*.note', 'artifacts/yolo_item_v1/logs/*',
      'artifacts/yolo_item_v1/train/args.yaml', 'artifacts/yolo_item_v1/train/results.csv',
      'artifacts/yolo_item_v1/train/weights/best.pt']),
    ('evidence-1210',
     '12-08~10 실물 실행 기록·재현 근거(사진 jpg·png, URDF 사본, 1 MB 넘는 로그 제외): 수거함 v2 시험 로그와 이전 search_spin 사본, BIN-LOOK FCL 결과, AprilTag·정렬·통로·들기 확인 기록, 본 바닥(odom 회전 과대) 측정, 사진 로그 시험, 실행 보고서 json',
     'docs(evidence): 12-08~10 실물 집기·수거함 실행 기록과 재현 근거(사진 제외)',
     ['artifacts/bin_v2_20261209/*', 'artifacts/bin_look_v1/result.json', 'artifacts/bin_look_v1/tests/*',
      'artifacts/bin_look_v1_k480wrong/result.json', 'artifacts/bin_tag_v1/**/*', 'artifacts/seen_floor_v1/**/*',
      'artifacts/photo_log_v1/tests/*', 'artifacts/apriltag_ref_check_20261210/RESULT.md',
      'artifacts/first_bin_20261210/reports/*', 'artifacts/demo_photos/**/*.json',
      'artifacts/search_spin_b1_20261210/*']),
    ('mission-run',
     'mission_run v1·v2 실행기·시험(v2: 처음 수거함 보기 자리·헷갈림 막기·미션 임시 태그 표·YOLO 기본 켬·종료 10 정지, Lv3 승인, Pi 설치 전)·처음 보기 자리 계산(세 지도 A·B·C)·명령서',
     'feat(mission-run): 미션 v2 — 처음 수거함 보기 자리(--turn 31·--move .583)·헷갈림 막기·임시 태그 표·YOLO 기본·종료 10 정지',
     [L + 'mission_run_v1/MISSION_RUN_V1_FIX.md', L + 'mission_run_v1/mission_run.py',
      L + 'mission_run_v1/test_mission_run.py',
      L + 'mission_run_v2/mission_run.py', L + 'mission_run_v2/test_mission_run.py', L + 'mission_run_v2/bin_tags_mission.json',
      L + 'mission_run_v2/install_mission_tags_to_pi.sh', L + 'mission_run_v2/red_items_measure.py',
      L + 'nav_cfg/firstbin_v1/firstbin_view.py', 'artifacts/firstbin_view_v1/result.json', 'artifacts/mission_run_v2/red_items_480.json',
      L + 'MISSION_V2_FIRSTBIN_REQUEST_20261210.md', L + 'MISSION_RUN_V2_COMMANDS_20261211.md',
      # 12-11 MISSION-LYING-OPEN(누운 물품 열기·실제 태그 표, Lv3 일시·조건부): 앞 판 사본·누운 채 운반 FCL 도구·요약(결과 json 2 MB는 1 MiB 넘어 뺌)
      'artifacts/mission_lying_open_v1/*.py', 'artifacts/mission_lying_open_v1/*.json', 'artifacts/mission_lying_open_v1/*.diff', 'artifacts/mission_lying_open_v1/*.sh',
      L + 'lying_carry_fcl_v1.py', 'artifacts/lying_carry_fcl_v1_summary.json', L + 'ROAM_SEARCH_DESIGN_20261211.md']),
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
      L + 'DATASET_REC_V1_REPORT_20261210.md', 'artifacts/dataset_rec_v1/test_runs/test_full.log',
      L + 'dataset_rec_v1/pi_health.py', L + 'dataset_rec_v1/test_pi_health.py',   # 12-11 D2(Pi CPU·overrun 기록만, Lv3 승인)
      L + 'DATASET_REC_D2_REQUEST_20261211.md', L + 'DATASET_REC_D2_rec_bag_fe5e332b_to_new.diff',
      'artifacts/orbit_real_v1/still_v2t/ros_log/ros2_control_node_3761_1796625796389.log']),   # test_pi_health가 읽는 실제 Pi 로그(144 KB)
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
      D + 'tests/test_*_250a0110.log', L + 'SMOOTH_NOBATT_*.diff', D + 'tests/test_smooth_no_battery_check.py',
      D + 'pi/install_smooth_nobatt_to_pi.sh']),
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
    ('yolo-near',
     'YOLO-NEAR N0(「VLA 261210 2」): 가까운 장면 콜라 자료 뽑기·검토 도구와 시험·계획·N0 보고, 뽑은 목록(사진 제외). 학습 0',
     'feat(yolo-near): 가까운 장면 YOLO 자료 뽑기·검토 도구(N0, 학습 전)',
     [L + 'yolo_near/yolo_near_extract.py', L + 'yolo_near/yolo_near_review.py', L + 'yolo_near/test_yolo_near.py',
      L + 'YOLO_NEAR_PLAN_20261210.md', L + 'YOLO_NEAR_N0_REPORT_20261211.md',
      'artifacts/yolo_near_v1/*.json', 'artifacts/yolo_near_v1/*.jsonl']),
    ('docs-1211',
     '12-11 명령서 정정: 사용자 "realsense의 RGB카메라는 무조건 640*360" → 옛 640×480 명령서(찌그러짐 촬영·여러 시점 촬영·그리퍼 측정)에 쓰지 않음 표시(Lv3 CAMERA-360-RUN 승인), 추적 파일 변경 기록',
     'docs(commands): D435 컬러 640×360만 — 옛 480 명령서에 쓰지 않음 표시',
     [L + 'CRUSHED_CAPTURE_COMMANDS.md', L + 'ORBIT_MULTI_V1_COMMANDS.md', L + 'MEAS_GRIPPER_COMMANDS_20261209.md',
      L + 'TRACKED_CHANGES.md']),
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
      'lessons/13-react/team_repo_20261210b/CLONE_SETUP.md', GITIGNORE_SRC, 'lessons/13-react/team_repo_20261210b/make_cmds.py',
      'artifacts/r6_nominal_v1/robot.urdf']),
    # 12-11: 「VLA 261210 2」 PC-CMDVEL-GUARD(Lv3 승인). 팀 저장소의 옛 PC /cmd_vel 도구 2개를 기록 폴더로 옮기고(REMOVE로 git rm),
    # lidar_explore_mock(0e1e29f2, 77·78 아니면 거부)을 갱신한다. retired/orig/drive_feedback.py는 튜터 파일 사본이라 넣지 않는다.
    # test_pc_cmdvel_guard: 3fc14730(2가 고침, Lv3 승인)부터 drive_feedback이 없으면 G1a·G1b만 SKIP해서 clone에서도 돈다 → 넣는다.
    ('pc-cmdvel-guard',
     'PC가 /cmd_vel을 직접 내는 옛 도구 정리(「VLA 261210 2」 PC-CMDVEL-GUARD, Lv3 승인): chat_drive.py·interrupt_vla.py를 lessons/13-react에서 빼고 artifacts/retired_cmdvel_20261211/로 옮김(쓰지 않음, 기록용), lidar_explore_mock.py는 모의 도메인 77·78이 아니면 거부, 시험 test_pc_cmdvel_guard. 팀 clone에는 drive_feedback.py(튜터 파일)가 없어 test_pc_cmdvel_guard G1a·G1b(--hardware /cmd_vel 막기)는 SKIP — 검증되지 않음, 출력에 \'SKIP G1a·G1b\' 줄이 찍힘',
     'fix(pc-cmdvel): PC가 /cmd_vel을 직접 내는 옛 도구 2개를 기록 폴더로 옮기고 lidar_explore_mock은 모의 도메인(77·78)만 허용',
     ['artifacts/retired_cmdvel_20261211/README.md', 'artifacts/retired_cmdvel_20261211/chat_drive.py',
      'artifacts/retired_cmdvel_20261211/interrupt_vla.py', 'artifacts/retired_cmdvel_20261211/orig/lidar_explore_mock.py',
      L + 'lidar_explore_mock.py', L + 'test_pc_cmdvel_guard.py']),
]
# 팀 저장소에서 git rm 할 파일(묶음별). waffle 쪽에 아직 있으면 생성기·commit_all 모두 멈춘다.
REMOVE = {'pc-cmdvel-guard': [L + 'chat_drive.py', L + 'interrupt_vla.py']}


def sha(p):
    h = hashlib.sha256()
    with open(p, 'rb') as f:
        for b in iter(lambda: f.read(1 << 20), b''):
            h.update(b)
    return h.hexdigest()


def expand(pats, claimed=frozenset()):
    """claimed: 어느 묶음이 이름으로 직접 적은 파일. glob에 걸려도 그 묶음 몫이라 여기서는 뺀다."""
    out = []
    for pat in pats:
        is_glob = any(c in pat for c in '*?[')
        hits = sorted(glob.glob(os.path.join(REPO, pat), recursive=True))
        hits = [h for h in hits if os.path.isfile(h)]
        if not hits:
            sys.exit('없음: ' + pat)
        for h in hits:
            rel = os.path.relpath(h, REPO)
            ext = os.path.splitext(rel)[1].lower()
            if ' ' in rel or '__pycache__' in rel or rel in WITHDRAWN:
                continue
            if is_glob and rel in claimed and rel not in pats:
                continue
            if ext in SKIP_EXT and not (ext == '.urdf' and rel.startswith(URDF_OK)) \
                    and not (ext == '.png' and rel.startswith(DATA_OK)):
                continue
            if os.path.getsize(h) > MAX and rel not in SIZE_OK:
                continue
            if rel not in out:
                out.append(rel)
    return out


def main():
    seen = {}
    rows = []
    short = {}
    claimed = frozenset(p for _, _, _, pats in BUNDLES for p in pats if not any(c in p for c in '*?['))
    ss = os.path.join(REPO, D + 'pi/search_spin.py')
    if O4_MARK not in open(ss, encoding='utf-8').read():
        HOLD['trash-o4'] = 'O4가 공유 search_spin(%s)에 아직 없음(기준판 28d14f5c = ALIGN-TRY 867247af + O4) — 「VLA 261210 3」 설치 뒤 생성기를 다시 돌린다' % sha(ss)[:8]
        HOLD['standing-face'] = 'standing_face가 O4 lying_pick을 import하므로 trash-o4와 함께 올린다(지금 보류)'
    ss8 = sha(ss)[:8]
    if ss8 != FINAL_SS8:
        HOLD['search-spin-1210'] = ('공유 search_spin이 %s — 최종 판 %s가 아직 공유 pi/에 없음(Pi 설치 때 「VLA 261210 1」이 87349677로 넣음). '
                                    '설치 뒤 생성기를 다시 돌린다' % (ss8, FINAL_SS8))
    for name, desc, msg, pats in BUNDLES:
        if name == 'search-spin-1210' and name not in HOLD:
            pats = pats + FINAL_TESTS
        files = expand(pats, claimed)
        for f in files:
            if f in seen:
                sys.exit('두 묶음에 같은 파일: %s (%s, %s)' % (f, seen[f], name))
            seen[f] = name
        rm_path = os.path.join(OUT, name + '.remove')
        if os.path.exists(rm_path):
            os.remove(rm_path)
        if name not in HOLD:
            lines = ['%s  %s\n' % (sha(os.path.join(REPO, f)), f) for f in files]
            with open(os.path.join(OUT, name + '.sha256'), 'w') as fh:
                fh.writelines(lines)
            if name in REMOVE:
                for r in REMOVE[name]:
                    # Lv3 TEAM-PUSH-CMDVEL 조건: 공백·와일드카드·'..'·절대경로는 git rm 범위가 커질 수 있어 멈춘다
                    if (not r or any(c in r for c in ' \t*?[') or r.startswith('/')
                            or '..' in r.split('/') or r != os.path.normpath(r)):
                        sys.exit('뺄 파일 경로가 안전하지 않음: %r (%s)' % (r, name))
                    if os.path.exists(os.path.join(REPO, r)):
                        sys.exit('뺄 파일이 waffle에 아직 있음: %s (%s)' % (r, name))
                with open(rm_path, 'w') as fh:
                    fh.writelines(r + '\n' for r in REMOVE[name])
        elif os.path.exists(os.path.join(OUT, name + '.sha256')):
            os.remove(os.path.join(OUT, name + '.sha256'))   # 보류 묶음은 목록 파일을 남기지 않는다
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
         '# make_cmds.py가 만든다. 팀 저장소 main에 커밋 %d개를 쌓는다. push는 하지 않는다(사용자가 따로).' % (len(rows) + 1),
         '# 실패(SHA 다름·안 올린 변경·?? 파일)하면 그 자리에서 멈춘다. 이미 올린 묶음은 "바뀐 것 없음"으로 건너뛴다.',
         '# 12-10 밤 늦게: 바뀐 파일 이름은 head로 먼저 자른 뒤 basename(전에는 head가 먼저 닫혀 xargs 13 시그널 경고가 찍힘, 동작은 같음)',
         '# 12-10 밤: LC_ALL=C를 전체에 걸면 git log의 한글이 <EC><8B>처럼 깨져 보여 sha256sum에만 건다(한국어 locale의 "실패" 대신 FAILED)',
         'T=${T:-$HOME/git/team/Lv3_M-O_Assignment}; W=$HOME/waffle-mpx-lyrical; LD=$W/lessons/13-react/team_repo_20261210b',
         'stop() { echo "멈춤: $*"; exit 1; }',
         'cd "$T" || stop "팀 저장소 없음 $T"',
         'git switch main || stop "브랜치 바꾸기 실패"',
         'git pull --ff-only || stop "pull 실패"',
         '[ -z "$(git status --porcelain --untracked-files=no)" ] || stop "팀 저장소에 커밋 안 된 변경이 있음(git status 확인)"',
         'one() {  # $1 묶음 이름, $2 커밋 메시지',
         '  local L=$LD/$1.sha256 F',
         '  echo "== $1"',
         '  (cd "$W" && LC_ALL=C sha256sum -c --quiet "$L") || stop "$1: waffle 쪽 SHA 다름(Claude에게 make_cmds.py 다시 돌려 달라고)"',
         '  F=$(awk \'{print $2}\' "$L")',
         '  (cd "$W" && cp --parents $F "$T/ros2_ws/src/") || stop "$1: 복사 실패"',
         '  (cd "$T/ros2_ws/src" && LC_ALL=C sha256sum -c --quiet "$L") || stop "$1: 팀 쪽 SHA 다름"',
         '  git add $(printf "ros2_ws/src/%s " $F) || stop "$1: git add 실패"',
         '  if [ -f "$LD/$1.remove" ]; then for R in $(cat "$LD/$1.remove"); do [ -e "$W/$R" ] && stop "$1: 뺄 파일이 waffle에 아직 있음 $R"; git rm -q --ignore-unmatch "ros2_ws/src/$R" || stop "$1: git rm 실패 $R"; done; fi',
         '  git status --porcelain | grep -q "^??" && stop "$1: 추적 안 되는 파일(??)이 남음"',
         '  local M="$2"',
         '  local P="${2%%:*}:"',
         '  if git --no-pager log --format=%s | cut -c1-${#P} | grep -qxF -- "$P"; then M="chore($1): 앞서 올린 묶음의 바뀐 파일 갱신 — $(git diff --cached --name-only | head -3 | xargs -r -n1 basename | paste -sd, -)"; fi',
         '  if git diff --cached --quiet; then echo "   바뀐 것 없음 — 건너뜀"; else git commit -q -m "$M" || stop "$1: 커밋 실패"; echo "   커밋 $(git diff --name-only HEAD~1 HEAD | wc -l)개 파일: $M"; fi',
         '}',
         'echo "== .gitignore"',
         'echo "%s  %s" | (cd "$W" && LC_ALL=C sha256sum -c --quiet) || stop ".gitignore 새 판 SHA 다름"' % (gsha, GITIGNORE_SRC),
         'cp "$W/%s" "$T/ros2_ws/src/.gitignore"' % GITIGNORE_SRC,
         'git add ros2_ws/src/.gitignore',
         'if git diff --cached --quiet; then echo "   바뀐 것 없음 — 건너뜀"; else git commit -q -m %s || stop ".gitignore 커밋 실패"; fi'
         % shlex.quote('chore(on_ros2_ws): .gitignore에서 *.npz·*.npy 차단 제거(큰 파일은 올리기 명령의 1 MiB 상한으로 거름)')]
    for name, desc, msg, files in rows:
        if name in HOLD:
            s.append('echo %s' % shlex.quote('== %s: 보류 — %s' % (name, HOLD[name])))
            continue
        s.append('one %s %s' % (name, shlex.quote(msg.format(**short))))
    s += ['echo "== 확인: ros2_ws 밖 변경(없어야 함)"',
          'git diff --name-only origin/main..HEAD | grep -v "^ros2_ws/" && stop "ros2_ws 밖이 바뀜"',
          'echo "== 아직 push 안 한 커밋 $(git log --oneline origin/main..HEAD | wc -l)개(바뀐 묶음 수만큼. 앞선 판은 push됨, 12-11 사용자 push origin bed85e4)"',
          'git --no-pager log --oneline origin/main..HEAD',
          'echo "끝. push는: cd $T && git push origin main"']
    path = os.path.join(OUT, 'commit_all.sh')
    with open(path, 'w') as fh:
        fh.write('\n'.join(s) + '\n')
    os.chmod(path, 0o755)


def write_doc(rows, short):
    T = '~/git/team/Lv3_M-O_Assignment'
    W = '~/waffle-mpx-lyrical'
    LD = W + '/lessons/13-react/team_repo_20261210b'
    B = 'main'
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
    for f in SIZE_OK:
        o.append('- **1 MiB 상한 예외:** `%s` (%.1f MB, SHA256 `%s`) — PC YOLO 노드 실행에 필요(사용자 12-10 "clone만으로 돌게", Lv3 확인).\n'
                 % (f, os.path.getsize(os.path.join(REPO, f)) / 1e6, sha(os.path.join(REPO, f))))
    o.append('\n')
    o.append('기록 시점 주요 SHA: search_spin %s · nav_seen %s · auto_teach %s · bin_tags %s · install_grip_table_to_pi.sh %s · smooth_arm_move %s.\n\n'
             % (short['search_spin'], short['nav_seen'], short['auto_teach'], short['bin_tags'], short['install'], short['smooth']))
    o.append('## 한 번에 하기 (권장)\n')
    o.append('아래 0~%d단계(push 빼고)를 `commit_all.sh`가 차례로 한다. 실패하면 그 자리에서 멈추고 이유를 찍는다. push는 하지 않는다.\n' % (len(rows) + 1))
    o.append('```bash\nbash %s/commit_all.sh\n```\n' % LD)
    o.append('- 앞선 판의 커밋은 모두 push됐다(12-11 사용자 push, origin `bed85e4`). 그 뒤 바뀐 묶음만 새 커밋이 생기고(앞서 올린 묶음이면 제목이 "갱신"), 나머지는 "바뀐 것 없음 — 건너뜀"이다. 마지막에 `아직 push 안 한 커밋 N개`와 목록이 나오면 정상이다. 그다음 push:\n')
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
    o.append('```bash\ncd %s && echo "%s  %s" | sha256sum -c --quiet && cp %s %s/ros2_ws/src/.gitignore && cd %s && git diff --stat && git add ros2_ws/src/.gitignore && git commit -m "chore(on_ros2_ws): .gitignore에서 *.npz·*.npy 차단 제거(큰 파일은 올리기 명령의 1 MiB 상한으로 거름)"\n```\n'
             % (W, gsha, GITIGNORE_SRC, GITIGNORE_SRC, T, T))
    o.append('- `git diff --stat`에 `.gitignore | 2 --`가 나와야 한다.\n\n')
    for i, (name, desc, msg, files) in enumerate(rows, 2):
        o.append('## %d. %s\n' % (i, name))
        if name in HOLD:
            o.append('**보류** — %s.\n\n' % HOLD[name])
            continue
        o.append('올리는 것: %s. 파일 %d개.\n' % (desc.format(**short), len(files)))
        o.append('```bash\nL=%s/%s.sha256 && cd %s && sha256sum -c --quiet $L && F=$(awk \'{print $2}\' $L) && cp --parents $F %s/ros2_ws/src/ && cd %s/ros2_ws/src && sha256sum -c --quiet $L && cd %s && git add $(printf "ros2_ws/src/%%s " $F) && git status --short | grep -c . && git status --short | grep "??"\n```\n'
                 % (LD, name, W, T, T, T))
        o.append('- `FAILED` 없이 숫자 하나(바뀐 파일 수, %d 이하)만 나오고 `??` 줄이 없어야 한다(마지막 grep이 아무것도 못 찾아 종료 코드 1인 것은 정상).\n' % len(files))
        if name in REMOVE:
            o.append('- 이 묶음은 팀 저장소에서 다음 파일을 뺀다(`git rm`, 기록 사본은 위 파일에 있음): %s\n' % ', '.join('`%s`' % r for r in REMOVE[name]))
            o.append('```bash\ncd %s && git rm -q --ignore-unmatch %s\n```\n' % (T, ' '.join('ros2_ws/src/' + r for r in REMOVE[name])))
        o.append('```bash\ncd %s && git commit -m "%s"\n```\n\n' % (T, msg.format(**short)))
    k = len(rows) + 2
    o.append('## %d. 확인 뒤 push (한 번)\n' % k)
    o.append('`ros2_ws/` 밖이 바뀌지 않았는지 보고 push한다. 첫 줄은 아무것도 안 나와야 한다.\n')
    o.append('```bash\ncd %s && git diff --name-only origin/%s..HEAD | grep -v \'^ros2_ws/\' ; git log --oneline origin/%s..HEAD | wc -l\n```\n' % (T, B, B))
    o.append('- 두 번째 숫자는 %d(이번 판 커밋 수)여야 한다.\n' % len([r for r in rows if r[0] not in HOLD]))
    o.append('```bash\ncd %s && git push origin %s\n```\n\n' % (T, B))
    o.append('## %d. clone 실행 확인 (push 뒤, 새 폴더에 clone)\n' % (k + 1))
    o.append('다른 PC처럼 새로 clone해서, 올린 파일이 그대로인지(sha256sum -c)와 코드가 저장소 위치와 상관없이 도는지(시험 5개) 본다. test_fold_stop은 1 MiB 넘는 FCL 결과(기록)를 읽는 항목 1개가 있어 clone에서는 그 1개가 실패하므로 넣지 않았다.\n')
    o.append('```bash\nrm -rf /tmp/clonecheck && git clone -q -b %s git@github.com:visualkhh/Lv3_M-O_Assignment.git /tmp/clonecheck && cd /tmp/clonecheck/ros2_ws/src && for L in %s/*.sha256; do sha256sum -c --quiet $L || echo "실패 $L"; done; echo SHA확인끝\n```\n' % (B, LD))
    o.append('```bash\ncd /tmp/clonecheck/ros2_ws/src && python3 -m compileall -q lessons artifacts/pi_runtime_snapshot_20261210 > /tmp/clonecheck_compile.log 2>&1; echo compile=$?; D=lessons/13-react/demo_nav_pick_test_20261207; python3 $D/tests/test_smooth_grip_ends.py $D/pi/smooth_arm_move.py | tail -1; python3 $D/tests/test_auto_teach.py | tail -1; python3 $D/tests/test_teach_phases.py | tail -1; python3 $D/tests/test_search_spin_logic.py | tail -1; ~/IsaacLab/.venv/bin/python lessons/13-react/export_m3_onnx.py | tail -1\n```\n')
    o.append('- compile=0, 시험 5개가 모두 통과(6/6 passed·ALL PASS·모두 argmax 같음)여야 한다. 이 PC에서 Claude가 같은 확인을 모의 clone으로 먼저 돌렸다(결과는 STATUS).\n\n')
    o.append('## 참고\n')
    o.append('- 다른 Pi·PC에 까는 순서는 `lessons/13-react/team_repo_20261210b/CLONE_SETUP.md`(pi-runtime 묶음에 들어 있음).\n')
    o.append('- 같은 파일이 두 묶음에 들어가지 않게 생성기가 검사한다.\n')
    with open(DOC, 'w') as fh:
        fh.write(''.join(o))


if __name__ == '__main__':
    main()
