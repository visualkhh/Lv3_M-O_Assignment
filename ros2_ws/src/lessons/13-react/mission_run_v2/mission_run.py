#!/usr/bin/env python3
"""MISSION-RUN-V2 (12-10 밤, 「VLA 261210 4」): 여러 물품 미션 — 물품마다 Pi search_spin.py --pick --bin 1회, 물품 사이 사람 확인.

v1(`mission_run_v1/`, Lv3 M1~M4·N1~N3)은 그대로 두고 새 폴더에 만든다. 설계 초안 MISSION_RUN_V2_DESIGN_20261210.md(「VLA 261210 3」).
바뀐 것(v1 대비):
  1. Pi SHA 대조 대상: search_spin.py가 import하는 같은 폴더 파일(nav_seen·lying_grasp·lying_pick·yolo_check·orbit_auto_roi·
     camera_scale)과 gripper 표·미션 태그 표(bin_tags_mission.json)까지. 값은 APPROVED_PI_SHA 한 곳(Lv3가 승인한 설치본)에서만 바꾼다.
  2. 여러 물품(2개 이상)은 Pi 미션 태그 표가 confirmed=true이고 SHA가 승인값일 때만(Lv3 M3: 수거함 식별 전 1개).
     사용자 12-11 "내가 알려주기전까지 그거(임시 대응표) 쓰고 알려주면 바꿔" → 미션은 search_spin --bin-tags bin_tags_mission.json
     (임시 표 30 캔·31 페트·32 팩, confirmed=true·provisional=true)을 쓴다. 공유 bin_tags.json(confirmed=false)은 그대로라 다른 세션의
     단독 --bin(어느 수거함이든 받음)은 바뀌지 않는다. 실제 대응을 받으면 이 파일 tags만 고치고 provisional=false.
     아니면 v1과 같이 1개만 받고 종료 2(폴더 안 만듦).
  3. 물품 사이 사람 확인: 결과 한 줄 + Pi 보고서 이름을 보여 주고 Enter(계속)/q(정지). 확인할 것 ① 팔이 정면(시작) 자세
     ② arm_watch 경고 없음 ③ 넣은 물품이 수거함 안. arm_watch는 PC 화면 도구라 자동 판정하지 않는다.
  4. 종료 코드 표를 최종 판(search_spin 05dfc64d = 867247af→28d14f5c→4cf28a62→01aaf143→05dfc64d, Lv3 설치 승인 12-11)에서 다시 뽑음 — 표·근거는 MISSION_V2_FIRSTBIN_REQUEST_20261210.md §1.
     v1 원칙 그대로: skip은 팔이 안 움직였을 때만(3·8, 세운 물품 14). 누운 물품의 14는 O4 내리기 중단(팔 움직이고 그리퍼 엶)도
     같은 코드라 stop. 11·12·13(그 자리 내려놓음)·9·그 밖은 stop, 255는 unknown.
  5. 헷갈림 막기(새): search_spin은 --item 높이(±--top-tol .035)로 후보를 거른다. 바닥에 남은 다른 물품의 꼭대기 높이가 목표와
     .035 안이면(세운 콜라 .133↔초코에몽 .118, 누운 물품끼리 모두) 다른 물품을 잡아 다른 수거함에 넣을 수 있다.
     → 그때는 --yolo(YOLO-LINK-01 찾기 확인, PC yolo_item_node 필요)일 때만 실행하고, 아니면 그 물품은 움직이지 않고
     'refused_confusable'로 넘긴다(바퀴·팔 0). 콜라의 빨강 비율 규칙(ITEM-COLOR-01, ≥.08)은 다른 물품을 못 거른다 — 원주 사진
     검토 상자(index_v1c, 480)로 잰 search_spin red_frac: 세운 초코에몽(초코) 82 %·라벨 없는 포켓볼 61 %·라벨 포켓볼 17 %가 ≥.08
     (세운 콜라 .415~.52, 12-11 측정 artifacts/mission_run_v2/red_items_480.json).
     바닥에 있는 물품 = --items 목록 중 아직 넣지 못한 것. 목록 밖 물품은 이 판정이 모른다 → 그래서 --yolo가 기본(9번).
  9. --yolo 기본 켬(사용자 12-11 "문제없다면 그것도 진행해"): 목록 밖 물품이 바닥에 있어도 찾기 확인에서 YOLO가 다른 물품을 뺀다.
     더 드는 시간은 찾기 확인 한 번에 3장(PC CPU 추론 장당 약 13~22 ms(노드 기록) + 전송, 상한 2.0 s) — 실물 Wi-Fi 왕복은 아직 안 잼(RUNLOG wait_ms).
     PC yolo_item_node가 없으면 search_spin이 시작 거부(종료 2, 바퀴·팔 0) → 미션 정지. 끄려면 --no-yolo(그때는 5번 헷갈림 거절).
  6. 누운 물품: search_spin --shape measured(TRASH-GRASP O4)로. LYING_OPEN이 False인 동안은 v1처럼 refused_not_approved.
     (Lv3 O4 순서: 설치 → 누운 콜라 1개 감시 실행 보고 → 그 뒤 미션에서 열지 Lv3 판단)
  7. 기록: 물품마다 Pi reports의 가장 새 pick_*.json 이름을 mission.jsonl에 남김(사진은 pull_photos.sh 그대로).
  8. --first-view(FIRSTBIN-NAV-01, 새): 첫 물품 전에 출발(설치도 ▶ +X)에서 '세 수거함 보기 자리'로 간다 — search_spin 단독 명령
     --turn θ → --move d → --turn −θ 세 번(이미 있는 명령: 회전 궤적 라이다 검사, 앞 라이다 ≥ d+.30일 때만 전진, Pi 앞 .30 정지).
     출발점에서 세 수거함 앞면이 1.55~1.82 m(> BIN_LIM R_MAX 1.35)라 지금은 한 바퀴 못 찾고 라이다만 보고 .30 m씩 전진하는 것을
     대신한다. 자리·각·거리는 nav_cfg/firstbin_v1/firstbin_view.py(세 지도 A·B·C 격자 + 놓는 오차·odom 오차 섞어 검사)에서 옴.
     0이 아니면 미션 정지. Nav2는 안 씀(0.6 m 안팎 한 번 이동이라 AMCL·nav_bridge 없이 기존 명령으로 충분 — 설계서 §C).
바꾸지 않은 것: PC는 /cmd_vel·/robot_task를 내지 않는다. 한 번에 Pi 실행 하나(ssh). 기본 dry. 재시도 없음. Nav2 안 씀
(처음 수거함 보기 자리도 8번처럼 기존 단독 명령으로). 실물 --run은 Lv3 승인·사용자 "로봇 사용 가능" 뒤.
사용:
  python3 mission_run.py --items coke250,pokeball_soda220_label,chocoemong190_choco            (dry: 명령·판정만)
  python3 mission_run.py --items coke250,pokeball_soda220_label,chocoemong190_choco --run           (--yolo 기본, 끄기 --no-yolo)
"""
import argparse
import json
import math
import os
from pathlib import Path
import re
import shlex
import subprocess
import sys
import time

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
OUT_ROOT = ROOT / 'artifacts/mission_run_v2'
PI_DEFAULT = 'pa23@pa23.local'
BASE = ('source ~/p3_capture_runtime_v13l/capture_env_v2t.bash && cd ~/p3_firstview_test_362b9b57 && '
        'ROS_LOG_DIR=/dev/shm/ros_log python3 search_spin.py')
# search_spin ITEM_TOP(05dfc64d~bc5148fa 같음)과 같은 값 — 헷갈림 막기에만 씀. 시험이 search_spin 원본과 대조한다.
ITEM_TOP = {
    'coke250': dict(standing=0.133, lying=0.0525),
    'pokeball_soda220_label': dict(standing=0.170, lying=0.0528),
    'pokeball_soda220_nolabel': dict(standing=0.170, lying=0.0528),
    'chocoemong190_choco': dict(standing=0.118, lying=0.045),
    'chocoemong190_matcha': dict(standing=0.118, lying=0.045),
}
ITEMS = tuple(ITEM_TOP)
TOP_TOL = 0.035            # search_spin --top-tol 기본값(미션은 바꾸지 않음)
# search_spin --standing-top-min 기본(CRUSHED-CAND-02, 05dfc64d~bc5148fa = .062 — 사용자 확정 12-11 "네 추천대로, 문제 생기면 다시 수정").
# 바뀌면 새 판과 함께 바꾼다. 시험이 search_spin 원본 item_top_lim·기본값과 대조한다. None은 하한 없는 옛 판(4cf28a62)용.
STANDING_TOP_MIN = 0.062
LYING_OPEN = True          # 12-11 사용자 "누운물품 집는거 아까 성공했어. 승인 받고 … 누운 물품도 승인받고 바로 올려"(3 O4 run 103100 종료 0, 집기만) → Lv3 MISSION-LYING-OPEN. 누운 물품은 --shape measured, 누운 14는 stop 그대로
RUN_MAX_ITEMS_UNCONFIRMED = 1   # Lv3 M3: 미션 태그 표 confirmed=false면 물품 1개
# Lv3 M1: Pi 미션 임시 폴더 ~/p3_firstview_test_362b9b57 파일이 모두 이 값과 같을 때만 실행(PI_STATE_CMD, 운영 ~/p3_demo_search search_spin은 대조 안 함 — 12-11 밤 확인). 옛 기록: 12-11 09:09 Pi 설치 뒤 4가 pi_state로 9개 모두 일치 확인.
APPROVED_PI_SHA = {
    'search_spin.py': '44c0d2634c86d4bb0a74a8521ba5e2faa6a9d19df70220de4fa681e3ed86ac45',  # ALIGN-LOOK-01 Lv3 조건 1(근거 x .275~.305 밖이면 다시 보기 생략) — 앞 707878ef(ALIGN-LOOK-01+J1-CARRY-01)
    'roam_mem.py': '33da99bdedfcd2b2372934933b51ff628e37c56d52096bd469c5669efee29a1c',   # MISSION-FIX2-01(12-12, 앞 02b82460) · MISSION-FIX-ALL-01 태그 추론·조사(앞 d8a6e0d0) · ROAM-SEARCH-02 v2(v1 기억 파일도 읽음): search_spin이 import
    'slip_guard.py': 'e1ba30271f0a676949df74068d260b7966e9b675f50a2184c985c09fb223fad1',   # SLIP-GUARD-01(3): search_spin이 import(빠지면 시작 안 됨)
    'lying_j1.py': 'f4abbcd6233eca4ed3c686a5c204ded832481b4f2d0424098ba898c9305b3138',   # J1-ENTRY-01→ASTAR-LIMIT-01(3): search_spin이 import(빠지면 시작 실패)
    'nav_seen.py': '17bed70a1f72d64c48690878e3b0d22f3c4ff267f94ecdf67c3607db1eb11c1a',   # ASTAR-LIMIT-01(3): A* 시간 상한 인자(누운 물품 go_spot만 씀)
    'lying_grasp.py': '592d0050635fd48ca8c3b76c1e8149a7542b2d8015ba55825b9ce7d99235ffc6',   # O2B-TABLE-01 (i)(3, 12-11 17:59 Pi 설치, Lv3 R3): 초코 넓은 면 창. 앞 판 7f14cbd7
    'lying_pick.py': '944b34965e4d8c0ca21779bb026bfa03aff906e88aebb167efba4d25fc6be6d6',   # FIRST-C-01(12-13 7회차 뒤: 처음 잰 값만 C면 건너뛰지 않고 끝 쪽 자리에서 다시 잼)+FIRST-DEPTH-01 연결, 앞 27270b8f. 이전 27270b8f MISSION-FIX2-01 치수표 확인+NEAR-SEE-01(12-12, 앞 44f381d7) · MISSION-FIX-ALL-01 BACK-RETRY(앞 c6e42fc8)
    'yolo_check.py': 'bcec4a856eeeedd0bc119f587246ccac3ee615bd05a8302e6ab855836c3b87d4',   # YOLO-PING-02(12-13 10회차): 시작 확인 연결 기다림·다시 보내기
    'orbit_auto_roi.py': '1d2875a6bfd29798dbf684977eeb3e7f36bc81c80b786f8fd3da36828aa29f5b',
    'camera_scale.py': '230a8bdd59ce3861b16c54674a7834082ca4b7ee393f5bec91d4412bb2436d53',
    'gripper_tip_table_v1.json': '8a361a05d759b7aca8f713090100d58a2570dbbd4f2a49bdc4daf58770360d47',
    'bin_tags_mission.json': '748864034852992ebe27e44ba679371dd2f71463ca90e015d5ced7b40a1d009d',   # 실제 대응 확인(사용자 12-11 "30 = 캔, 31 = 페트, 32 = 종이팩 맞아"), provisional=false
}
# FIRSTBIN-NAV-01: firstbin_view.py result.json(view_layout)에서 옴 — 시험이 대조. 출발은 설치도 ▶(.55, .55, +X)에 사람이 놓음.
FIRST_VIEW = dict(turn1_deg=31.0, move_m=0.583)   # firstbin_view.py cfd67baa → result.json b1612147: layout (1.05,.85), A·B·C all_ok,
                                                  # 오차 섞은 수거함 거리 .955~1.342(R_MAX 1.35까지 .008 — 얇음, Lv3 보고)
FIRST_VIEW_FWD = 0.40   # FIRSTVIEW-FWD-01(12-11 밤 사용자 "40cm 이동시킨 곳에선 32번도 보였거든"): 처음 보기 자리에서 출발 방향으로 더 감(m) — Claude 제안값(사용자 관찰)
                        # 설치도 명목(수거함 x 2.2, y .5/1.0/1.5)으로 (1.45, .85)에서 세 수거함 .76~.99 m(BIN_LIM .50~1.35 안)
TAGS_MARK = '---BIN_TAGS---'
LAUNCH_MARK = '---LAUNCH---'
PI_STATE_CMD = ('cd ~/p3_firstview_test_362b9b57 && sha256sum ' + ' '.join(APPROVED_PI_SHA) +
                f' && echo {TAGS_MARK} && cat bin_tags_mission.json && echo {LAUNCH_MARK} && cat ~/p3_demo_search/photos/CURRENT')
PI_LAST_REPORT_CMD = 'cd ~/p3_demo_search/reports && ls -t pick_*.json 2>/dev/null | head -1'
# END-STATE-01: 마지막 보고서의 끝 그리퍼 값(search_spin done()이 적음) → JSON 한 줄 {"f": 파일, "g": end_gripper 또는 null}
PI_LAST_GRIP_CMD = ('cd ~/p3_demo_search/reports && f=$(ls -t pick_*.json 2>/dev/null | head -1) && [ -n "$f" ] && python3 -c '
                    '\'import json,sys\nd=json.load(open(sys.argv[1]))\ng=[s["end_gripper"] for s in d.get("steps",[]) if isinstance(s,dict) and "end_gripper" in s]\n'
                    'print(json.dumps(dict(f=sys.argv[1],g=g[-1] if g else None)))\' "$f"')
# 종료 코드 → (분류, 설명). 근거(4cf28a62 기준 줄 번호, 05dfc64d에 10 추가)는 MISSION_V2_FIRSTBIN_REQUEST_20261210.md §1.
POLICY = {
    0: ('done', '넣음'),
    3: ('skip', '수거함 또는 물품 못 찾음 — 집기 팔 동작 미시작(보기 자세·복귀 팔 이동은 있음). 어느 쪽인지는 Pi pick 보고서 bin_tag_match 유무로 확인(Codex 12-11 H)'),
    8: ('skip', 'IK 범위 밖 → 팔 안 움직임'),
    255: ('unknown', 'ssh 실패·연결 끊김 → 로봇 상태 모름, 사람 확인 필요'),
}
POLICY_BY_ORI = {   # 같은 코드라도 자세에 따라 팔이 움직였는지가 다름
    (14, 'standing'): ('skip', '집기 전 다시 재기·마지막 재기 실패 → 팔 안 내림'),
    (14, 'lying'): ('stop', '누운 물품 14: 창 밖(팔 0)과 O4 내리기 중단(팔 움직이고 그리퍼 엶)이 같은 코드 → 사람 확인'),
}
STOP_NOTES = {
    2: '시작 거부(설정·센서·표·YOLO 노드 — --yolo면 PC yolo_item_node 켜졌는지 확인)', 4: '운반·이동 중 정지(전류·센서·Abort) — 든 채일 수 있음, 팔 아래 받치기',
    5: '회전·전진 안전 거부(Blocked) — 운반 중 막힘(search_spin 4189행)이면 물품을 든 채일 수 있음: 사람이 받치고 확인', 6: '집기 자리 재관측 실패', 7: '팔이 정면 자세 아님·집기 미허용 물품/자세',
    9: '판정상 빈손(다시 찾아 잡기까지 빈손이거나 다시 못 찾음, GRASP-RETRY-01)이나 잡음 판정은 참고용 → 그리퍼에 물품이 있을 수 있음, 사람 확인',
    11: 'Pi가 든 물품을 봄/운반 자세 없음/TF 없음(그 자리 내려놓음)', 12: '운반 길이 상한 넘음(내려놓음)',
    13: '정렬점에서 수거함 다시 보기·맞춤 실패 또는 LO 꺼짐(내려놓음)', 130: 'Ctrl+C·연결 끊김·SIGTERM',
    10: '회전·이동 시간 초과(명령 각·거리 못 채움, 원인 모름)',
    15: '바퀴는 돌았는데 라이다로 본 움직임이 모자람(선 걸림·끼임·바퀴 문제 의심, SLIP-GUARD-01) — 바퀴 정지·팔 그 자리, 물품을 든 채일 수 있음: 사람이 받치고 확인'}   # 「VLA 261210 1」 BIN_LOOK 명령서와 같은 문구(Lv3), TIMEOUT-RC-01


EMPTY_SKIP_RC = {9}
FIRST_VIEW_CONTINUE_RC = {5, 10}   # FIRSTVIEW-ON-02 Lv3 수정: 처음 보기가 이 코드로 끝나고 끝 그리퍼 열림이면 그 자리에서 미션 계속(나머지 코드는 멈춤)
BLOCK_LATER_RC = {5}   # ROT-BLOCK-03(12-13 10회차 다시: 찾기 막힘 무한 대기 → 사용자 "페트병 먼저 치우고 가면되잖아"): 막힘(5)+빈손 확실 → 나중에 다시   # MISSION-SKIP-EMPTY-01(12-13 6회차: 말차 빈손 9 → 미션 정지라 콜라·페트 안 함, 사용자 "먼저 고쳐")


def empty_skip(rc, end_gripper):
    """빈손 판정 종료 9인데 끝 그리퍼가 열려 있으면(search_spin done()이 적은 end_gripper.open, 관절 > .016) 빈손이 확실 →
    그 물품만 건너뛰고 다음 물품. 끝 그리퍼 값을 못 읽었거나 닫혀 있으면 지금처럼 정지(사람 확인)."""
    return rc in EMPTY_SKIP_RC and isinstance(end_gripper, dict) and end_gripper.get('open') is True


def classify(rc, ori='standing'):
    if (rc, ori) in POLICY_BY_ORI:
        return POLICY_BY_ORI[(rc, ori)]
    if rc in POLICY:
        return POLICY[rc]
    return 'stop', STOP_NOTES.get(rc, f'모르는 종료 코드 {rc}')


def parse_items(spec):
    out = []
    for tok in spec.split(','):
        tok = tok.strip()
        if not tok:
            continue
        item, _, ori = tok.partition(':')
        ori = ori or 'standing'
        if item not in ITEMS or ori not in ('standing', 'lying'):
            raise ValueError(f'목록 밖 물품/자세: {tok}')
        out.append((item, ori))
    if not out:
        raise ValueError('물품이 없음')
    if len({i for i, _ in out}) != len(out):
        raise ValueError('같은 물품이 두 번 있음')
    return out


def top_lim(item, ori, tol=TOP_TOL, standing_min=None):
    """search_spin 높이 거름 범위 (lo, hi) 복제.
    standing_min None = 지금 판(4cf28a62: |top−기대| ≤ tol, 1409행).
    값 있음 = CRUSHED-CAND-02 판의 item_top_lim(세움 하한만 min(기대−tol, standing_min), 하한 ≥ .02). 시험이 원본과 대조."""
    exp = ITEM_TOP[item][ori]
    if standing_min is None:
        return exp - tol, exp + tol
    lo = exp - tol
    if ori == 'standing':
        lo = min(lo, standing_min)
    return max(0.02, lo), exp + tol


def confusable(target, others, tol=TOP_TOL, standing_min=None):
    """target=(item, ori)과 바닥에 남은 others 중 search_spin 높이 거름을 함께 통과할 수 있는 물품 목록.
    - 누운 다른 물품: 명목 꼭대기가 target 범위 [lo, hi] 안이면.
    - 세운 다른 물품: 세운 채 찌그러진 물품도 바닥에 있다(사용자 12-11 "세운 채 찌그러진 물품은 넣어야해", 실측 콜라2 .081·
      초코2 .074, 「VLA 261210 2」 CRUSHED-CAND-02). 세운 물품은 찌그러져도 꼭대기가 명목보다 높아지지 않고 낮아질 수만
      있으므로 명목 꼭대기 ≥ lo면 헷갈림으로 본다. 하한(standing_min) 판이 아니어도 마찬가지(예: 찌그러진 세운 포켓볼 .12가
      지금 판의 세운 콜라 범위 .098~.168에 듦)."""
    lo, hi = top_lim(*target, tol=tol, standing_min=standing_min)
    out = []
    for o in others:
        if o == target:
            continue
        h = ITEM_TOP[o[0]][o[1]]
        if (o[1] == 'standing' and h >= lo - 1e-9) or lo - 1e-9 <= h <= hi + 1e-9:
            out.append(o)
    return out


def fmt_start(so):
    return f'{so[0]:.4f},{so[1]:.4f},{so[2]:.5f}'


def pi_command(item, ori, max_carry, yolo=False, mem=None, mem_kinds=None, start_odom=None):
    if not 0.3 <= max_carry <= 3.0:
        raise ValueError('--bin-max-carry 0.3..3.0 m만')
    cmd = f'{BASE} --pick --item {item} --orientation {ori} --bin --bin-max-carry {max_carry:g} --bin-tags bin_tags_mission.json'
    if ori == 'lying':
        cmd += ' --shape measured --lying-j1 --lying-align-look'   # J1-CARRY-01(12-13 사용자): 끝 쪽 자리 두 곳 모두 못 가면 J1 돌려 잡기 → 든 채 j1 0 → 운반
    if yolo:
        cmd += ' --yolo'
    if mem:   # ROAM-SEARCH-01 (a): 같은 미션의 물품 실행들이 기억 표(본 태그·물품 덩어리)를 이어 씀(같은 launch일 때만 search_spin이 읽음)
        if not re.fullmatch(r'~/p3_demo_search/mem/mission_[0-9T]+(_[A-Za-z0-9]+)?\.json', mem):
            raise ValueError('기억 파일은 ~/p3_demo_search/mem/mission_<미션 시각>.json만')
        cmd += f' --mem {mem}'
        if mem_kinds:   # ROAM-SEARCH-02 Q3: 미션 물품 전부(기억은 이 합집합으로 넣고 쓸 때 이 실행 물품으로 거름)
            ks = ','.join(f'{k}:{o}' for k, o in mem_kinds)
            if not re.fullmatch(r'[a-z0-9_]+:(standing|lying)(,[a-z0-9_]+:(standing|lying))*', ks):
                raise ValueError('--mem-kinds 모양 틀림')
            cmd += f' --mem-kinds {ks}'
        if start_odom is not None:   # START-ODOM-01(Lv3 ROAM odom 원점 (1)): 경기장은 사람이 ▶에서 확인한 odom으로만
            cmd += f' --start-odom={fmt_start(start_odom)}'   # '=' 붙임: x가 음수면 argparse가 옵션으로 읽음(12-11 19:37 실물)
    return cmd


def mem_path(stamp, launch=None):
    """ROAM-SEARCH-01 (a)·MEM-SHARE-01: 기억 파일 키 = (대화 stamp, 출발 launch)(Lv3 MISSION-FIX-ALL-01 조건 1).
    launch가 바뀌면(odom 원점이 달라짐) 같은 대화라도 다른 파일 — 옛 launch 기억을 덮거나 읽지 않음."""
    tag = re.sub(r'[^A-Za-z0-9]', '', launch or '')[-24:]
    return f'~/p3_demo_search/mem/mission_{stamp}' + (f'_{tag}' if tag else '') + '.json'


FIRST_VIEW_ALT = 0.30   # FIRSTVIEW-DETOUR-01(12-11 사용자 "처음 촬영 위치가 경로가 하나는 아니잖아"): 처음 보기 자리 길이 막히면 둘레 .30 m 안 다른 자리(Claude 제안값)


def first_view_cmds(mem=None, mem_kinds=None, start_odom=None):
    """출발 ▶ → 처음 보기 자리. 전진은 --move-alt(막히면 본 바닥 칸 안 우회·근처 자리). 기억 표가 있으면 전진에도 넘겨
    길을 막은 낮은 쓰레기 후보를 기억(LOWOBS-TRASH-01, 다음 물품 찾기 힌트)."""
    t, d = FIRST_VIEW['turn1_deg'], FIRST_VIEW['move_m']
    if t is None or d is None or not (0 < d <= 1.0) or not (-90 <= t <= 90):
        raise ValueError('FIRST_VIEW 값 없음/범위 밖')
    mv = f'{BASE} --move {d:g} --move-alt {FIRST_VIEW_ALT:g}'
    if mem:
        if not re.fullmatch(r'~/p3_demo_search/mem/mission_[0-9T]+(_[A-Za-z0-9]+)?\.json', mem):
            raise ValueError('기억 파일은 ~/p3_demo_search/mem/mission_<미션 시각>.json만')
        mv += f' --mem {mem}'
        if mem_kinds:
            mv += ' --mem-kinds ' + ','.join(f'{k}:{o}' for k, o in mem_kinds)
        if start_odom is not None:
            mv += f' --start-odom={fmt_start(start_odom)}'
    so = f' --start-odom={fmt_start(start_odom)}' if start_odom is not None else ''   # START-ZONE-01(12-13): 회전 실행도 출발 구역 칸을 알게
    out = [f'{BASE} --turn {t:g}{so}', mv, f'{BASE} --turn {-t:g}{so}']
    if FIRST_VIEW_FWD:   # FIRSTVIEW-FWD-01
        out.append(mv.replace(f' --move {d:g} ', f' --move {FIRST_VIEW_FWD:g} ', 1))
    if mem:   # TAG-SURVEY-01(12-11 사용자): 처음 보기 자리에서 태그 30·31·32를 보고 기억(두 개면 나머지 자리 추론)
        out.append(tag_survey_cmd(mem, start_odom))
    return out


def tag_survey_cmd(mem, start_odom=None):
    """TAG-SURVEY-01: 그 자리에서 수거함 보기 자세로 0°·±25°를 보며 태그를 기억 표에(search_spin --tag-survey)."""
    if not re.fullmatch(r'~/p3_demo_search/mem/mission_[0-9T]+(_[A-Za-z0-9]+)?\.json', mem or ''):
        raise ValueError('기억 파일은 ~/p3_demo_search/mem/mission_<미션 시각>.json만')
    c = f'{BASE} --tag-survey --mem {mem}'
    if start_odom is not None:
        c += f' --start-odom={fmt_start(start_odom)}'
    return c


# START-ODOM-01(Lv3 ROAM odom 원점 (1) (a)~(c)): 사람이 "출발 ▶에 있음"을 확인한 순간 /odom 1번(읽기 전용, 발행 0) + launch 표시
START_PY = r"""import math, os, sys, time, rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
try:
    print('LAUNCH ' + open(os.path.expanduser('~/p3_demo_search/photos/CURRENT')).read().strip())
except OSError:
    print('LAUNCH -')
rclpy.init(); n = Node('mission_start_odom_once'); r = []
n.create_subscription(Odometry, '/odom', r.append, qos_profile_sensor_data)
t = time.time()
while not r and time.time() - t < 5.0:
    rclpy.spin_once(n, timeout_sec=0.2)
if not r:
    print('NO_ODOM'); sys.exit(3)
m = r[-1]; p = m.pose.pose; q = p.orientation
age = time.time() - (m.header.stamp.sec + m.header.stamp.nanosec * 1e-9)
print('POSE %.4f %.4f %.5f' % (p.position.x, p.position.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))))
print('AGE %.3f' % age)
"""
START_CMD = 'bash -lc ' + shlex.quote('source ~/p3_capture_runtime_v13l/capture_env_v2t.bash && python3 -c ' + shlex.quote(START_PY))
START_FILE = OUT_ROOT / 'start_odom.json'
START_AGE_MAX = 1.0   # Lv3 (c): 1 s 넘게 오래된 /odom이면 끔


def parse_start(out):
    out = out or ''
    lm = re.findall(r'^LAUNCH (\S+)$', out, re.M)
    pm = re.findall(r'^POSE (-?\d+\.\d+) (-?\d+\.\d+) (-?\d+\.\d+)$', out, re.M)
    am = re.findall(r'^AGE (-?\d+\.\d+)$', out, re.M)
    launch = lm[-1] if lm and lm[-1] != '-' else None
    return (tuple(float(v) for v in pm[-1]) if pm else None), (float(am[-1]) if am else None), launch


def start_pose_matches(start, current):
    """처음 보기의 상대 이동은 현재도 출발 기준 근처(.05m·3°)일 때만. 저장된 기준 존재만으로는 부족."""
    try:
        return (len(start) == len(current) == 3 and all(math.isfinite(v) for v in (*start, *current))
                and math.hypot(start[0] - current[0], start[1] - current[1]) <= 0.05
                and abs(math.remainder(start[2] - current[2], 2 * math.pi)) <= math.radians(3))
    except (TypeError, ValueError):
        return False


def get_start_odom(reader, ask, path=None, log=None):
    """→ (출발 odom (x, y, yaw) 또는 None, 설명). None이면 기억(경기장)·출발 지점/처음 보기 자리 이동을 끔(fail-closed).
    (a) 사람이 ▶에 있다고 답한 순간 읽음 (b) ▶에 없으면 같은 launch의 저장값(그 launch 첫 확인 값, 다시 ▶ 확인하면 새 값) (c) 못 읽음·> 1 s 끔."""
    path = Path(path or START_FILE)
    try:
        store = json.loads(path.read_text(encoding='utf-8'))
    except (OSError, ValueError):
        store = {}
    if not isinstance(store, dict):
        store = {}
    ans = (ask('로봇이 출발 ▶에 있나요? (y/n) ') or '').strip().lower()
    at_start = ans in ('y', 'yes', 'ㅇ', '네', '예', '응', '어', '있어', '맞아')
    try:
        pose, age, launch = parse_start(reader())
    except Exception as e:   # noqa: BLE001
        pose, age, launch, err = None, None, None, str(e)
    else:
        err = None
    rec = dict(event='start_odom', answer=ans, at_start=at_start, pose=pose, age=age, launch=launch, err=err)
    if launch is None:
        so, why = None, 'launch 표시(사진 폴더 CURRENT)를 못 읽음 → 기억·출발 지점 이동 끔'
    elif pose is None or age is None or not (-0.5 <= age <= START_AGE_MAX):
        so, why = None, f'/odom을 못 읽거나 오래됨(나이 {age}) → 기억·출발 지점 이동 끔'
    elif at_start:
        if pose is None or age is None or not (-0.5 <= age <= START_AGE_MAX):
            so, why = None, f'/odom을 못 읽거나 오래됨(나이 {age}) → 기억·출발 지점 이동 끔'
        else:
            so = pose
            old = store.get(launch)
            store[launch] = dict(odom=list(pose), t=time.strftime('%Y-%m-%dT%H:%M:%S'), prev=None if old is None else old.get('odom'))
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_text(json.dumps(store, ensure_ascii=False, indent=1), encoding='utf-8')
            why = f'출발 ▶ 확인·odom ({pose[0]:.3f}, {pose[1]:.3f}, {pose[2]:.3f}) 저장(launch {launch})'
    elif launch in store:
        so = tuple(store[launch]['odom'])
        why = f'▶에 없음 → 같은 launch {launch}의 저장값 ({so[0]:.3f}, {so[1]:.3f}, {so[2]:.3f}) 다시 씀'
    else:
        so, why = None, f'▶에 없고 이 launch({launch}) 저장값 없음 → 기억·출발 지점 이동 끔'
    rec.update(start_odom=None if so is None else list(so), why=why)
    if log:
        log(rec)
    return so, why


_TURN_RE = re.compile(r'회전 끝: ([-+]?\d+(?:\.\d+)?)°')
_MOVE_RE = re.compile(r'이동 끝: ([-+]?\d+(?:\.\d+)?) m')


def parse_first_view_out(out):
    """Pi search_spin 화면 출력에서 실제 회전각(°)·이동 거리(m). 없으면 None.
    Lv3 Q4b (a): 옛 판(4cf28a62 1833·3651행)은 --turn/--move가 시간 초과로 덜 가도 종료 0이었다 → 실제 값을 기록만 한다.
    최종 판 05dfc64d는 시간 초과면 종료 10(TIMEOUT-RC-01)이고, 이 기록은 그대로 둔다.
    차이 기준으로 멈추지 않는다(Lv3: 기준 새로 만들지 않음). 근본 수정은 search_spin 담당 세션(Q4b (c))."""
    t = _TURN_RE.findall(out or '')
    m = _MOVE_RE.findall(out or '')
    got = dict(actual_deg=float(t[-1]) if t else None, actual_m=float(m[-1]) if m else None)
    if re.search(r'이동 끝: [^\n]*\(우회', out or ''):
        got['move_detour'] = True
    return got


FWD_REFUSE_RE = re.compile(r'앞 [0-9.]+ m라 [0-9.]+ m 전진 안 함')   # search_spin --move: 움직이기 전 거부(바퀴 0) 문구


def fwd_skip(i, cmd, rc, out):
    """FIRSTVIEW-FWD-SKIP-01(12-13 7회차 사용자 "a~d 모두": 처음 보기 +0.40 전진이 앞 라이다로 움직이기 전 거부 → 미션 전체 정지).
    처음 보기 4번째 명령(FIRSTVIEW-FWD-01 추가 전진)이 종료 5이고 출력에 '전진 안 함'(움직이기 전 거부)이 있을 때만 True.
    가다 멈춘 종료 5·다른 코드·다른 명령은 그대로 멈춤."""
    return (bool(FIRST_VIEW_FWD) and i == 3 and rc == 5 and f' --move {FIRST_VIEW_FWD:g} ' in cmd
            and FWD_REFUSE_RE.search(out or '') is not None)


def run_first_view(runner, log, mem=None, mem_kinds=None, start_odom=None):
    """→ None(도착) 또는 정지 사유. 각 명령 0이 아니면 그 자리에서 멈춤(바퀴만 움직였고 팔 0).
    예외 FIRSTVIEW-FWD-SKIP-01: 추가 +0.40 전진이 움직이기 전 거부되면 그 단계만 건너뛰고 태그 조사로 감."""
    for i, cmd in enumerate(first_view_cmds(mem, mem_kinds, start_odom)):
        log(dict(event='first_view', cmd=cmd))
        out = ''
        try:
            res = runner(cmd, capture=True)
            rc, out = res if isinstance(res, tuple) else (res, '')
        except KeyboardInterrupt:
            rc = 130
        log(dict(event='first_view_end', cmd=cmd, rc=rc, **parse_first_view_out(out)))
        tr = re.findall(r'\[쓰레기 후보\][^\n]*', out or '')
        if tr:   # LOWOBS-TRASH-01: 처음 보기 길을 막은 낮은 쓰레기 후보(search_spin 출력)
            log(dict(event='trash_seen', lines=tr))
        ts = re.findall(r'\[태그 조사\][^\n]*', out or '')
        if ts:   # TAG-SURVEY-01
            log(dict(event='tag_survey', lines=ts))
        if rc != 0 and fwd_skip(i, cmd, rc, out):
            line = FWD_REFUSE_RE.search(out).group(0)
            log(dict(event='first_view_fwd_skip', cmd=cmd, rc=rc, line=line,
                     why='추가 전진이 움직이기 전 거부(바퀴 0) → 이 단계만 건너뜀, 태그 조사(0°·±25°)와 수거함 찾기 회전이 태그를 봄'))
            print(f'[처음 보기] +{FIRST_VIEW_FWD:g} m 더 가기는 {line}(바퀴 안 움직임) → 이 단계만 건너뛰고 다음으로', flush=True)
            continue
        if rc != 0:
            return f'처음 보기 자리 이동 중 종료 {rc}({STOP_NOTES.get(rc, "모르는 코드") if rc != 255 else "ssh 끊김"})'
    return None


def parse_state(out):
    """PI_STATE_CMD 출력 → (sha dict, bin_tags dict 또는 None)."""
    head, _, tail = (out or '').partition(TAGS_MARK)
    tail = tail.partition(LAUNCH_MARK)[0]
    got = {}
    for line in head.splitlines():
        parts = line.split()
        if len(parts) == 2 and len(parts[0]) == 64:
            got[parts[1]] = parts[0]
    try:
        tags = json.loads(tail) if tail.strip() else None
    except ValueError:
        tags = None
    return got, tags


def pi_state(reader, expected_launch=None):
    """→ (sha_ok, confirmed, note). 읽기 실패·불일치·표 모양 틀림은 모두 sha_ok False(fail-closed)."""
    try:
        out = reader()
    except Exception as e:      # noqa: BLE001
        return False, False, f'Pi 상태 읽기 실패: {e}'
    if expected_launch is not None:
        current = out.partition(LAUNCH_MARK)[2].strip()
        if current != expected_launch:
            return False, False, '출발 기준 launch가 달라짐/읽기 실패 → 재확인 필요'
    got, tags = parse_state(out)
    bad = {k: (got.get(k) or '없음')[:8] for k, v in APPROVED_PI_SHA.items() if got.get(k) != v}
    if bad:
        return False, False, f'Pi SHA 불일치: {bad}'
    if not isinstance(tags, dict) or not isinstance(tags.get('confirmed'), bool):
        return False, False, 'Pi bin_tags_mission.json 모양 틀림'
    note = 'Pi SHA 일치' + ('' if tags['confirmed'] else ', 미션 태그 표 confirmed=false')
    if tags.get('provisional'):
        note += ', 수거함 대응은 임시 표(30 캔·31 페트·32 팩, 사용자 12-11 — 실제 대응 아님)'
    return True, tags['confirmed'], note


def ssh_reader(pi, cmd):
    def read():
        r = subprocess.run(['ssh', pi, cmd], capture_output=True, text=True, timeout=30)
        if r.returncode:
            raise RuntimeError(f'ssh exit {r.returncode}')
        return r.stdout
    return read


def ssh_runner(pi):
    def run(cmd, capture=False):
        """capture=False(물품 실행): v1과 같음. capture=True(처음 보기 이동만): 화면에 그대로 보이면서 출력도 모아
        (rc, 출력)을 돌려줌 — 실제 각·거리 기록용(Lv3 Q4b (a))."""
        host = pi.split('@')[-1]
        for _ in range(10):
            if subprocess.call(['getent', 'hosts', host], stdout=subprocess.DEVNULL) == 0:
                break
            time.sleep(1)
        else:
            return (255, '') if capture else 255
        argv = ['ssh', '-tt', pi, 'bash -lc ' + shlex.quote(cmd)]
        if not capture:
            return subprocess.call(argv)
        buf = []
        with subprocess.Popen(argv, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, errors='replace') as p:
            try:
                for line in p.stdout:
                    sys.stdout.write(line); sys.stdout.flush(); buf.append(line)
                return p.wait(), ''.join(buf)
            except BaseException:     # Ctrl+C 등: subprocess.call과 같이 ssh를 끝내고 올림
                p.kill(); p.wait()
                raise
    return run


CONFIRM_TEXT = ('다음 물품 전에 확인: ① 팔이 정면(시작) 자세 ② arm_watch 경고 없음 ③ 넣은 물품이 수거함 안(넣었다면).\n'
                '계속은 Enter, 정지는 q + Enter: ')


def read_end_grip(grip_reader, before):
    """END-STATE-01: (end_gripper dict 또는 None, 이유). 실행 전과 같은 보고서(새 보고서 없음)면 None."""
    try:
        d = json.loads((grip_reader() or '').strip() or 'null')
    except Exception as e:   # noqa: BLE001
        return None, f'읽기 실패({e.__class__.__name__})'
    if not isinstance(d, dict) or not d.get('f'):
        return None, '보고서 없음'
    if before is not None and d['f'] == before:
        return None, '새 보고서 없음(실행이 기록 전에 끝남)'
    g = d.get('g')
    return (g if isinstance(g, dict) else None), ('끝 그리퍼 값 없음' if not isinstance(g, dict) else 'ok')


def run_mission(items, runner, log, max_carry=1.5, clock=time.time, state_reader=None, report_reader=None, grip_reader=None,
                ask=None, yolo=False, max_items=None, first_view=False, mem=None, start_odom=None, tag_survey=False, start_here=False):
    """runner(cmd) -> 종료 코드. 한 번에 하나, stop/unknown이면 남은 물품은 실행하지 않는다
    (MISSION-SKIP-EMPTY-01: 종료 9라도 끝 그리퍼가 열려 있으면 skip — 다음 물품 계속).
    start_here: 사람이 출발 ▶를 확인한 직후(그 뒤 로봇 명령 없음) — 첫 search_spin 명령에만 --start-here(START-ZONE-01 Lv3 A1).
    state_reader가 있으면 매 물품 전에 Pi SHA·bin_tags를 읽어(Lv3 M1) 불일치면 정지. 첫 읽기의 confirmed가 false면
    물품 1개만(Lv3 M3). max_items는 시험용 상한(없으면 위 규칙). ask(prompt)->문자열: 물품 사이 사람 확인."""
    if state_reader is not None and max_items is None:
        ok, conf, note = pi_state(state_reader)
        log(dict(event='pi_state', ok=ok, confirmed=conf, note=note))
        if not ok:
            raise ValueError(note)
        max_items = len(items) if conf else RUN_MAX_ITEMS_UNCONFIRMED
    if max_items is not None and len(items) > max_items:
        raise ValueError(f'물품 {len(items)}개 > {max_items}개(미션 태그 표 confirmed=false — 수거함 식별 전, Lv3 M3)')
    if start_here and start_odom is not None:   # START-ZONE-01 Lv3 A1: 출발 구역 새로 계산은 ▶ 확인 직후 첫 명령만
        _run0, _first = runner, [True]

        def runner(cmd, *aa, **kw):
            if _first[0]:
                _first[0] = False
                if ' --start-odom=' in cmd:
                    cmd += ' --start-here'
                    log(dict(event='start_here', cmd=cmd))
            return _run0(cmd, *aa, **kw)
    results = []
    stopped = None
    placed = set()
    if first_view:
        if state_reader is not None:
            ok, _, note = pi_state(state_reader)
            log(dict(event='pi_state', item='first_view', ok=ok, note=note))
            stopped = None if ok else note
        if not stopped:
            fv_before = None
            if grip_reader is not None and report_reader is not None:   # ROT-BLOCK-02 D5: 처음 보기 전 마지막 보고서(새 것인지 가리려고)
                try:
                    fv_before = (report_reader() or '').strip() or None
                except Exception:   # noqa: BLE001
                    fv_before = None
            stopped = run_first_view(runner, log, mem, items, start_odom)
            if stopped and grip_reader is not None:   # ROT-BLOCK-02 D5(12-13 9회차 212650: 처음 보기 Ctrl+C → 빈손인데 '든 채일 수 있음')
                eg, egw = read_end_grip(grip_reader, fv_before)
                log(dict(event='first_view_grip', end_gripper=eg, end_gripper_why=egw, stopped=stopped))
                # FIRSTVIEW-ON-02(12-13): 처음 보기는 수거함 보는 덤 — 종료 5·10이고 끝 그리퍼가 열려 있으면(빈손) 그 자리에서 미션 계속
                fv_rc = re.search(r'종료 (\d+)', stopped)   # Lv3 FIRSTVIEW-ON-02 수정: 허용 목록 — 5(막힘)·10(이동 끝 자리 어긋남)+빈손만 계속, 2·4·15 등은 멈춤
                if (isinstance(eg, dict) and eg.get('open') is True and fv_rc is not None and int(fv_rc.group(1)) in FIRST_VIEW_CONTINUE_RC):
                    log(dict(event='first_view_fail_continue', why=stopped))
                    print(f'[처음 보기] {stopped} — 빈손(그리퍼 열림)이라 이 자리에서 미션을 계속합니다(수거함은 집은 뒤 돌며 찾음)', flush=True)
                    stopped = None
    elif tag_survey and mem:   # TAG-SURVEY-01: llm_mission이 처음 보기 자리로 데려온 뒤(--first-view 없이) 태그만 조사
        cmd = tag_survey_cmd(mem, start_odom)
        log(dict(event='first_view', cmd=cmd))
        out = ''
        try:
            res = runner(cmd, capture=True)
            rc, out = res if isinstance(res, tuple) else (res, '')
        except KeyboardInterrupt:
            rc = 130
        log(dict(event='first_view_end', cmd=cmd, rc=rc))
        ts = re.findall(r'\[태그 조사\][^\n]*', out or '')
        if ts:
            log(dict(event='tag_survey', lines=ts))
        if rc == 130:
            stopped = '태그 조사 중 Ctrl+C'
        elif rc != 0:
            log(dict(event='tag_survey_skip', rc=rc, why='태그 조사 실패 — 기억 힌트 없이 미션 계속(조사는 힌트일 뿐)'))
    todo = list(items)   # ROT-BLOCK-03: 막혀서 미룬 물품을 뒤에 다시 붙임(넣은 물품이 새로 생겼을 때만 → 끝남)
    for i, (item, ori) in enumerate(todo):
        if stopped:
            results.append(dict(item=item, orientation=ori, status='not_run', why=f'미션 정지 뒤({stopped})'))
            continue
        if ask is not None and results and 'rc' in results[-1]:   # 바로 앞 물품이 실제로 실행됐을 때만(거절은 움직임 0)
            prev = results[-1]
            ans = ask(f"[물품 {i}/{len(items)} 끝] {prev['item']} → {prev['status']} ({prev.get('rc')}: {prev.get('why')})"
                      f"{' · Pi 보고서 ' + prev['report'] if prev.get('report') else ''}\n" + CONFIRM_TEXT)
            log(dict(event='human_check', before=item, answer=ans))
            if (ans or '').strip().lower() == 'q':
                stopped = '사람 확인에서 정지(q)'
                results.append(dict(item=item, orientation=ori, status='not_run', why=stopped))
                continue
        if ori == 'lying' and not LYING_OPEN:
            results.append(dict(item=item, orientation=ori, status='refused_not_approved',
                                why='누운 물품은 O4 첫 실물 보고 뒤 Lv3가 열 때까지(LYING_OPEN False)'))
            log(dict(event='refused', **results[-1]))
            continue
        on_floor = [it for it in items if it != (item, ori) and it[0] not in placed]
        conf = confusable((item, ori), on_floor, standing_min=STANDING_TOP_MIN)
        if conf and not yolo:
            results.append(dict(item=item, orientation=ori, status='refused_confusable',
                                why=f'바닥에 높이 ±{TOP_TOL} 안 물품 {[c[0] + ":" + c[1] for c in conf]} → --yolo 없이는 다른 물품을 잡을 수 있음'))
            log(dict(event='refused', **results[-1]))
            continue
        if state_reader is not None:
            ok, _, note = pi_state(state_reader)
            log(dict(event='pi_state', item=item, ok=ok, note=note))
            if not ok:
                stopped = note
                results.append(dict(item=item, orientation=ori, status='not_run', why=f'미션 정지({note})'))
                continue
        cmd = pi_command(item, ori, max_carry, yolo=bool(yolo), mem=mem, mem_kinds=items, start_odom=start_odom)
        t0 = clock()
        log(dict(event='start', item=item, orientation=ori, cmd=cmd, confusable_on_floor=[c[0] for c in conf], t=t0))
        before = None
        if grip_reader is not None and report_reader is not None:   # END-STATE-01: 실행 전 마지막 보고서(새 것인지 가리려고)
            try:
                before = (report_reader() or '').strip() or None
            except Exception:   # noqa: BLE001
                before = None
        try:
            rc = runner(cmd)
        except KeyboardInterrupt:
            rc = 130
        kind, note = classify(rc, ori)
        rec = dict(item=item, orientation=ori, rc=rc, status=kind, why=note, seconds=round(clock() - t0, 1))
        if report_reader is not None:
            try:
                rec['report'] = (report_reader() or '').strip() or None
            except Exception as e:   # noqa: BLE001 — 기록만, 판단에 안 씀
                rec['report'] = None
                rec['report_error'] = str(e)
        if grip_reader is not None:   # END-STATE-01
            rec['end_gripper'], rec['end_gripper_why'] = read_end_grip(grip_reader, before)
        if kind == 'stop' and empty_skip(rc, rec.get('end_gripper')):   # MISSION-SKIP-EMPTY-01
            kind = 'skip'
            note = (f'집기 실패(다시 잡기까지 빈손) — 끝에 그리퍼가 열려 있어(관절 {rec["end_gripper"].get("pos")}) 빈손이 확실 '
                    '→ 이 물품만 건너뛰고 다음 물품')
            rec.update(status=kind, why=note, skip_empty=True)
        elif kind == 'stop' and rc in BLOCK_LATER_RC and isinstance(rec.get('end_gripper'), dict) and rec['end_gripper'].get('open') is True:
            kind = 'skip'   # ROT-BLOCK-03
            note = (f'막힘(종료 {rc}) — 끝에 그리퍼가 열려 있어(관절 {rec["end_gripper"].get("pos")}) 빈손이 확실 '
                    '→ 이 물품은 미루고 다음 물품 먼저, 넣은 물품이 생기면 끝에 다시')
            rec.update(status=kind, why=note, skip_block=True, placed_at_skip=len(placed))
        results.append(rec)
        log(dict(event='end', **rec))
        if kind == 'done':
            placed.add(item)
        if kind in ('stop', 'unknown'):
            stopped = f'종료 {rc}: {note}'
        if not stopped and i == len(todo) - 1:   # ROT-BLOCK-03: 마지막 물품 뒤 — 미룬 물품 중 그 뒤 넣은 물품이 생긴 것을 다시
            again = [r for r in results if r.get('skip_block') and not r.get('requeued') and r['item'] not in placed
                     and len(placed) > r['placed_at_skip']]
            for r in again:
                r['requeued'] = True
                todo.append((r['item'], r['orientation']))
            if again:
                log(dict(event='retry_blocked', items=[r['item'] for r in again], placed=sorted(placed)))
    by = lambda s: list(dict.fromkeys(r['item'] for r in results if r['status'] == s and not (s == 'skip' and r['item'] in placed)))  # noqa: E731
    summary = dict(placed=by('done'), skipped=by('skip'), refused=by('refused_not_approved'),
                   refused_confusable=by('refused_confusable'), not_run=by('not_run'),
                   unknown_robot_state=by('unknown'), stopped=stopped, results=results)
    log(dict(event='summary', **summary))
    return summary


ITEM_KO = {'coke250': '콜라 캔', 'pokeball_soda220_label': '포켓볼 페트(라벨)', 'pokeball_soda220_nolabel': '포켓볼 페트(라벨 없음)',
           'chocoemong190_choco': '초코에몽', 'chocoemong190_matcha': '초코에몽(말차)'}
ORI_KO = {'standing': '세운', 'lying': '누운'}
STATUS_KO = {'done': '수거함에 넣음', 'skip': '건너뜀', 'stop': '멈춤', 'unknown': '로봇 상태 모름', 'not_run': '안 함',
             'refused_not_approved': '거절(아직 안 열림)', 'refused_confusable': '거절(비슷한 물품과 헷갈림)'}


def _it(r):
    return f"{ORI_KO.get(r.get('orientation'), '')} {ITEM_KO.get(r.get('item'), r.get('item'))}".strip()


def say(rec):
    """미션 기록 한 줄 → 사람이 읽는 한국어 문장(화면용). 모르는 이벤트는 짧게 key=값."""
    e = rec.get('event')
    if e == 'start_odom':
        so = rec.get('start_odom')
        return (f"출발 ▶ 위치 기억: odom ({so[0]:.2f}, {so[1]:.2f}), 방향 {math.degrees(so[2]):.0f}°" if so
                else f"출발 위치를 못 정함 — {rec.get('why', '')}")
    if e == 'first_view_disabled':
        return f"처음 보기 자리 이동은 안 함({rec.get('why', '')})"
    if e == 'first_view':
        c = rec.get('cmd', '')
        m = re.search(r'--(turn|move) (-?[0-9.]+)', c)
        if m:
            return f"처음 보기 자리로: {'제자리 ' + m.group(2) + '° 회전' if m.group(1) == 'turn' else m.group(2) + ' m 직진'} 시작"
        if '--tag-survey' in (rec.get('cmd') or ''):
            return '처음 보기 자리에서 수거함 태그 조사(제자리 좌우로 보기) 시작'
        return '처음 보기 자리로 이동 시작'
    if e == 'first_view_end':
        ok = rec.get('rc') == 0
        got = rec.get('actual_deg'), rec.get('actual_m')
        did = (f"{got[0]:.1f}° 돎" if got[0] is not None else '') + (f"{got[1]:.2f} m 감" if got[1] is not None else '')
        head = '끝' if ok else f"멈춤(종료 {rec.get('rc')})"
        if '--tag-survey' in (rec.get('cmd') or ''):
            return f"수거함 태그 조사 {head}"
        return f"처음 보기 이동 {head}{(' — ' + did) if did else ''}"
    if e == 'trash_seen':
        return f"처음 보기 길에서 치울 쓰레기 후보 {len(rec.get('lines') or [])}개를 봄(기억해 둠)"
    if e == 'tag_survey':   # TAG-SURVEY-01: search_spin 출력 줄 그대로(이미 한국어)
        return ' / '.join(l.replace('[태그 조사] ', '') for l in rec.get('lines') or []) or '태그 조사 끝'
    if e == 'tag_survey_skip':
        return f"태그 조사 실패(종료 {rec.get('rc')}) — 기억 힌트 없이 미션 계속"
    if e == 'pi_state':
        return 'Pi 프로그램 확인됨' if rec.get('ok') else f"Pi 프로그램이 승인 판과 다름 → 시작 안 함({rec.get('note')})"
    if e == 'human_check':
        return f"사람 확인 답: {rec.get('answer')!r}"
    if e == 'refused':
        return f"{_it(rec)}: {STATUS_KO.get(rec.get('status'), rec.get('status'))} — {rec.get('why')}"
    if e == 'start':
        return f"{_it(rec)} 찾아 집어서 수거함에 넣기 시작" + (' (바닥에 비슷한 높이 물품 있음 → YOLO로 구별)' if rec.get('confusable_on_floor') else '')
    if e == 'end':
        st = STATUS_KO.get(rec.get('status'), rec.get('status'))
        return (f"{_it(rec)}: {st} ({rec.get('seconds')} 초)" + ('' if rec.get('status') == 'done' else f" — 종료 {rec.get('rc')}: {rec.get('why')}")
                + (f" · 보고서 {rec['report']}" if rec.get('report') else ''))
    if e == 'summary':
        parts = []
        for k, ko in (('placed', '넣음'), ('skipped', '건너뜀'), ('refused', '거절'), ('refused_confusable', '헷갈림 거절'),
                      ('not_run', '안 함'), ('unknown_robot_state', '상태 모름')):
            if rec.get(k):
                parts.append(f"{ko} {', '.join(ITEM_KO.get(x, x) for x in rec[k])}")
        return '미션 정리: ' + (' / '.join(parts) or '한 것 없음') + (f" — 멈춘 까닭: {rec['stopped']}" if rec.get('stopped') else '')
    return ', '.join(f'{k}={v}' for k, v in rec.items() if k not in ('t', 'cmd'))


def dry_plan(items, max_carry, yolo, mem=None):
    """--run 없이: 물품마다 명령과 미리 아는 거절(누운 물품·헷갈림, 모두 넣었다고 가정)을 보여 줌."""
    rows = []
    for i, (item, ori) in enumerate(items):
        on_floor = [it for it in items[i + 1:]]   # 앞 물품은 넣었다고 가정(가장 좋은 경우)
        conf = confusable((item, ori), on_floor, standing_min=STANDING_TOP_MIN)
        note = None
        if ori == 'lying' and not LYING_OPEN:
            note = '실행 안 함: 누운 물품은 LYING_OPEN 뒤'
        elif conf and not yolo:
            note = f'실행 안 함: 헷갈림 {[c[0] for c in conf]} → --yolo 필요'
        rows.append(dict(item=item, orientation=ori, cmd=None if note else pi_command(item, ori, max_carry, yolo, mem=mem, mem_kinds=items), note=note))
    return rows


def main(argv=None, ask=input):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--items', required=True, help='item:orientation,... (orientation 생략 = standing). 바닥에 있는 물품 그대로, 넣을 순서대로')
    p.add_argument('--bin-max-carry', type=float, default=2.5)   # CARRY-2.5(12-13 평가 2회차 152055: 콜라 잡고 운반 길 1.60 m > 1.5라 내려놓음) — 2.5는 Claude 제안값(경기장 안 되짚기+정렬점 길이)
    p.add_argument('--yolo', dest='yolo', action='store_true', default=True,
                   help='search_spin --yolo(찾기 확인) — 기본 켬(사용자 12-11). PC에서 yolo_item/run_node.sh가 떠 있어야 함')
    p.add_argument('--no-yolo', dest='yolo', action='store_false', help='YOLO 끔 — 그때 높이가 겹치는 물품은 헷갈림 거절(바퀴·팔 0)')
    p.add_argument('--mem-stamp', default=None, help='MEM-SHARE-01(12-11): 기억 파일 이름 시각을 이 값으로(llm_mission이 대화 시작 시각을 줘 대화 안 미션끼리 수거함·덩어리 기억을 이어 씀)')
    p.add_argument('--no-mem', action='store_true', help='ROAM-SEARCH-01 (a) 기억 표 끔(물품 실행마다 search_spin --mem 안 줌 → 전과 같음)')
    p.add_argument('--first-view', action='store_true', help='첫 물품 전 출발점 → 세 수거함 보기 자리(FIRSTBIN-NAV-01)')
    p.add_argument('--tag-survey', action='store_true', help='TAG-SURVEY-01: 첫 물품 전 그 자리에서 태그 조사만(이미 처음 보기 자리에 있을 때, 기억 켬일 때만)')
    p.add_argument('--start-launch', default=None, help='출발 좌표를 확인한 launch 식별자. 좌표만 넘겨 이전 launch를 재사용하지 않음')
    p.add_argument('--start-odom', default=None, help='START-ODOM-01: 출발 ▶ odom "x,y,yaw"(llm_mission이 줌). 없고 --run·기억 켬이면 시작 때 ▶ 확인 질문')
    p.add_argument('--start-here', action='store_true',
                   help='START-ZONE-01 Lv3 A1: --start-odom이 지금 막 ▶에서 사람이 확인한 값이고 그 뒤 로봇이 안 움직였음(llm_mission이 줌) → 첫 search_spin 명령에 --start-here')
    p.add_argument('--run', action='store_true', help='실제 Pi 실행(없으면 dry: 명령만 출력)')
    p.add_argument('--pi', default=os.environ.get('P3_PI', PI_DEFAULT))
    a = p.parse_args(argv)
    items = parse_items(a.items)
    so = None
    if a.start_odom is not None:
        try:
            so = tuple(float(v) for v in a.start_odom.split(','))
            assert len(so) == 3 and all(math.isfinite(v) for v in so) and math.hypot(so[0], so[1]) < 20 and abs(so[2]) <= 4
        except (ValueError, AssertionError):
            print(f'--start-odom 모양 틀림: {a.start_odom}'); return 2
    if not a.run:
        if a.first_view:
            for c in first_view_cmds(None if a.no_mem else mem_path(time.strftime('%Y%m%dT%H%M%S')), items, so):
                print(json.dumps(dict(first_view=c), ensure_ascii=False))
        for r in dry_plan(items, a.bin_max_carry, a.yolo, mem=None if a.no_mem else mem_path(time.strftime('%Y%m%dT%H%M%S'))):   # dry는 지금 시각으로 보여 줌(실행 때는 미션 시작 시각)
            print(json.dumps(r, ensure_ascii=False))
        print('(dry: 아무것도 실행하지 않음. 앞 물품을 모두 넣었다고 가정한 판정. 실제 실행은 --run, Lv3 승인·사용자 "로봇 사용 가능" 뒤.'
              f' YOLO {"켬(기본) — PC yolo_item_node 필요" if a.yolo else "끔(--no-yolo)"})')
        return 0
    reader = ssh_reader(a.pi, PI_STATE_CMD)
    ok, conf, note = pi_state(reader)
    if not ok:
        print(f'시작 안 함: {note}'); return 2
    print(f'[Pi] {note}', flush=True)     # 임시 대응표면 '실제 대응 아님'이 화면에 보이게
    print('[YOLO] ' + ('켬(기본) — PC yolo_item_node가 꺼져 있으면 첫 물품에서 종료 2(바퀴·팔 0)로 멈춤' if a.yolo
                       else '끔(--no-yolo) — 높이가 겹치는 물품은 헷갈림 거절, 목록 밖 물품은 못 거름'), flush=True)
    if not conf and len(items) > RUN_MAX_ITEMS_UNCONFIRMED:
        print(f'--run은 물품 {RUN_MAX_ITEMS_UNCONFIRMED}개만(Pi 미션 태그 표 confirmed=false — 수거함 식별 전, Lv3 M3) → 실행 안 함'); return 2
    stamp = time.strftime('%Y%m%dT%H%M%S')
    if a.mem_stamp is not None:   # MEM-SHARE-01: 같은 대화의 앞 미션이 본 수거함 태그·덩어리를 이어 씀(수거함 찾기 회전 줄임)
        if not re.fullmatch(r'[0-9]{8}T[0-9]{6}', a.mem_stamp):
            print(f'--mem-stamp 모양 틀림: {a.mem_stamp}'); return 2
        mem_stamp = a.mem_stamp
    else:
        mem_stamp = stamp
    pre = []
    origin_launch = a.start_launch
    start_here = bool(a.start_here and so is not None)
    if so is None and (not a.no_mem or a.first_view):   # 기억을 꺼도 first_view는 출발 기준 확인 필요
        so, why = get_start_odom(ssh_reader(a.pi, START_CMD), ask, log=pre.append)
        start_here = bool(so is not None and any(r.get('event') == 'start_odom' and r.get('at_start') for r in pre[-1:]))
        origin_launch = next((r.get('launch') for r in reversed(pre) if r.get('event') == 'start_odom'), None)
        print(f'[출발] {why}', flush=True)
        if so is None:
            a.no_mem = True
            print('[기억] 출발 odom 없음 → 이번 미션은 기억 표 끔(--no-mem과 같음)', flush=True)
    if so is None and a.first_view:
        a.first_view = False
        pre.append(dict(event='first_view_disabled', why='출발 odom 확인 불가'))
        print('[처음 보기] 출발 odom 없음 → 처음 보기 이동 끔(물품 미션만)', flush=True)
    if so is not None:
        try:
            cur, age, launch = parse_start(ssh_reader(a.pi, START_CMD)())
            bound = origin_launch is not None and launch == origin_launch and age is not None and -0.5 <= age <= START_AGE_MAX
        except Exception:
            bound = False
        if not bound:
            print('[출발] 좌표를 확인한 launch와 현재가 다르거나 읽기 실패 → 실행 안 함, 출발을 다시 확인하세요')
            return 2
        if a.first_view and not start_pose_matches(so, cur):
            a.first_view = False
            pre.append(dict(event='first_view_disabled', why='현재 자세가 확인한 출발 기준과 다름'))
            print('[처음 보기] 현재 출발 자리 아님 → 상대 처음 보기 이동 끔', flush=True)
        raw_reader = reader
        def reader():
            out = raw_reader()
            if out.partition(LAUNCH_MARK)[2].strip() != origin_launch:
                raise ValueError('출발 기준 launch 변경/읽기 실패 → 기존 기억·출발 좌표 실행 거부')
            return out
    out = OUT_ROOT / stamp
    out.mkdir(parents=True, exist_ok=False)
    f = open(out / 'mission.jsonl', 'x', buffering=1)

    def log(rec):
        f.write(json.dumps(rec, ensure_ascii=False) + '\n')   # 파일은 JSON 그대로(분석용)
        print('[미션]', say(rec), flush=True)                  # 화면은 한국어 문장(12-11 사용자 "로그를 자연어로")
    for rec in pre:
        log(rec)
    mem_m = None if a.no_mem else mem_path(mem_stamp, origin_launch)
    if mem_m is not None:   # Lv3 MISSION-FIX-ALL-01 조건 1: 키 기록
        log(dict(event='mem_file', path=mem_m, stamp=mem_stamp, launch=origin_launch, shared=a.mem_stamp is not None))
        print(f'[기억] 기억 파일 {mem_m}(대화 {mem_stamp}, launch {origin_launch})', flush=True)
    try:
        s = run_mission(items, ssh_runner(a.pi), log, a.bin_max_carry, state_reader=reader,
                        report_reader=ssh_reader(a.pi, PI_LAST_REPORT_CMD), grip_reader=ssh_reader(a.pi, PI_LAST_GRIP_CMD), ask=ask, yolo=a.yolo,
                        max_items=len(items) if conf else RUN_MAX_ITEMS_UNCONFIRMED, first_view=a.first_view,
                        mem=None if a.no_mem else mem_m, start_odom=None if a.no_mem else so,
                        tag_survey=a.tag_survey and not a.first_view, start_here=start_here)
    finally:
        f.close()
    return 0 if not s['stopped'] else 1


if __name__ == '__main__':
    sys.exit(main())
