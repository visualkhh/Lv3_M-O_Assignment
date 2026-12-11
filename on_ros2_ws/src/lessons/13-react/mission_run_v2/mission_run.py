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
BASE = ('source ~/p3_capture_runtime_v13l/capture_env_v2t.bash && cd ~/p3_demo_search && '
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
# Lv3 M1: Pi ~/p3_demo_search 파일이 모두 이 값과 같을 때만 실행. 12-11 09:09 Pi 설치 뒤 4가 pi_state로 9개 모두 일치 확인.
APPROVED_PI_SHA = {
    'search_spin.py': 'd18e124a322e067869a30ecfe4b9c59006507f8c0d900f5e33973d7541fb5aec',   # ROAM-SEARCH-02(12-11, 4, Lv3 승인·Pi 설치): 7bf135f7(J1-ENTRY-01, 3) + 다가가며 확인·모든 종류 기억·물품 없음 칸·다음 보기 자리(--mem일 때만)
    'roam_mem.py': 'd8a6e0d0630bf108f9b56d4fd8f2f6a5348efe3bb983fc26ce1b02d3fb5eca58',   # ROAM-SEARCH-02 v2(v1 기억 파일도 읽음): search_spin이 import
    'lying_j1.py': '1f1b716b97d78d2739423b4d564f13615f033c58b3a64ede8363fd60e36d14e9',   # J1-ENTRY-01(3): search_spin이 import(빠지면 시작 안 됨, --lying-j1 기본 꺼짐이라 미션 동작 영향 없음)
    'nav_seen.py': '23f76db75f3385e8e2f7e045736bb1797346bc0045256329ac15c86fb427fa85',
    'lying_grasp.py': '7f14cbd7caa3ef89d9034b3b3c599d97c9393286e69f9717d4fa78e54e4176f3',
    'lying_pick.py': 'c6e42fc8f753e3f1b7674d3dc47aeab5b0e3a7df2dd61f0fd3b4f98d5f260e3b',
    'yolo_check.py': '94e79b7a4affd78cd0d1913305205d3f114e95a73d3900d1e789072366b8f42e',
    'orbit_auto_roi.py': '1d2875a6bfd29798dbf684977eeb3e7f36bc81c80b786f8fd3da36828aa29f5b',
    'camera_scale.py': '230a8bdd59ce3861b16c54674a7834082ca4b7ee393f5bec91d4412bb2436d53',
    'gripper_tip_table_v1.json': '8a361a05d759b7aca8f713090100d58a2570dbbd4f2a49bdc4daf58770360d47',
    'bin_tags_mission.json': '748864034852992ebe27e44ba679371dd2f71463ca90e015d5ced7b40a1d009d',   # 실제 대응 확인(사용자 12-11 "30 = 캔, 31 = 페트, 32 = 종이팩 맞아"), provisional=false
}
# FIRSTBIN-NAV-01: firstbin_view.py result.json(view_layout)에서 옴 — 시험이 대조. 출발은 설치도 ▶(.55, .55, +X)에 사람이 놓음.
FIRST_VIEW = dict(turn1_deg=31.0, move_m=0.583)   # firstbin_view.py cfd67baa → result.json b1612147: layout (1.05,.85), A·B·C all_ok,
                                                  # 오차 섞은 수거함 거리 .955~1.342(R_MAX 1.35까지 .008 — 얇음, Lv3 보고)
TAGS_MARK = '---BIN_TAGS---'
PI_STATE_CMD = ('cd ~/p3_demo_search && sha256sum ' + ' '.join(APPROVED_PI_SHA) +
                f' && echo {TAGS_MARK} && cat bin_tags_mission.json')
PI_LAST_REPORT_CMD = 'cd ~/p3_demo_search/reports && ls -t pick_*.json 2>/dev/null | head -1'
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
    5: '회전·전진 안전 거부(Blocked)', 6: '집기 자리 재관측 실패', 7: '팔이 정면 자세 아님·집기 미허용 물품/자세',
    9: '판정상 빈손이나 잡음 판정은 참고용 → 그리퍼에 물품이 있을 수 있음, 사람 확인',
    11: 'Pi가 든 물품을 봄/운반 자세 없음/TF 없음(그 자리 내려놓음)', 12: '운반 길이 상한 넘음(내려놓음)',
    13: '정렬점에서 수거함 다시 보기·맞춤 실패 또는 LO 꺼짐(내려놓음)', 130: 'Ctrl+C·연결 끊김·SIGTERM',
    10: '회전·이동 시간 초과(명령 각·거리 못 채움, 원인 모름)'}   # 「VLA 261210 1」 BIN_LOOK 명령서와 같은 문구(Lv3), TIMEOUT-RC-01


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


def pi_command(item, ori, max_carry, yolo=False, mem=None, mem_kinds=None):
    if not 0.3 <= max_carry <= 3.0:
        raise ValueError('--bin-max-carry 0.3..3.0 m만')
    cmd = f'{BASE} --pick --item {item} --orientation {ori} --bin --bin-max-carry {max_carry:g} --bin-tags bin_tags_mission.json'
    if ori == 'lying':
        cmd += ' --shape measured'
    if yolo:
        cmd += ' --yolo'
    if mem:   # ROAM-SEARCH-01 (a): 같은 미션의 물품 실행들이 기억 표(본 태그·물품 덩어리)를 이어 씀(같은 launch일 때만 search_spin이 읽음)
        if not re.fullmatch(r'~/p3_demo_search/mem/mission_[0-9T]+\.json', mem):
            raise ValueError('기억 파일은 ~/p3_demo_search/mem/mission_<미션 시각>.json만')
        cmd += f' --mem {mem}'
        if mem_kinds:   # ROAM-SEARCH-02 Q3: 미션 물품 전부(기억은 이 합집합으로 넣고 쓸 때 이 실행 물품으로 거름)
            ks = ','.join(f'{k}:{o}' for k, o in mem_kinds)
            if not re.fullmatch(r'[a-z0-9_]+:(standing|lying)(,[a-z0-9_]+:(standing|lying))*', ks):
                raise ValueError('--mem-kinds 모양 틀림')
            cmd += f' --mem-kinds {ks}'
    return cmd


def mem_path(stamp):
    """ROAM-SEARCH-01 (a): 미션마다 새 기억 파일(앞 미션 기억을 쓰지 않음 — 물품은 미션 시작 때 놓인 것, Lv3 Q2)."""
    return f'~/p3_demo_search/mem/mission_{stamp}.json'


def first_view_cmds():
    t, d = FIRST_VIEW['turn1_deg'], FIRST_VIEW['move_m']
    if t is None or d is None or not (0 < d <= 1.0) or not (-90 <= t <= 90):
        raise ValueError('FIRST_VIEW 값 없음/범위 밖')
    return [f'{BASE} --turn {t:g}', f'{BASE} --move {d:g}', f'{BASE} --turn {-t:g}']


_TURN_RE = re.compile(r'회전 끝: ([-+]?\d+(?:\.\d+)?)°')
_MOVE_RE = re.compile(r'이동 끝: ([-+]?\d+(?:\.\d+)?) m')


def parse_first_view_out(out):
    """Pi search_spin 화면 출력에서 실제 회전각(°)·이동 거리(m). 없으면 None.
    Lv3 Q4b (a): 옛 판(4cf28a62 1833·3651행)은 --turn/--move가 시간 초과로 덜 가도 종료 0이었다 → 실제 값을 기록만 한다.
    최종 판 05dfc64d는 시간 초과면 종료 10(TIMEOUT-RC-01)이고, 이 기록은 그대로 둔다.
    차이 기준으로 멈추지 않는다(Lv3: 기준 새로 만들지 않음). 근본 수정은 search_spin 담당 세션(Q4b (c))."""
    t = _TURN_RE.findall(out or '')
    m = _MOVE_RE.findall(out or '')
    return dict(actual_deg=float(t[-1]) if t else None, actual_m=float(m[-1]) if m else None)


def run_first_view(runner, log):
    """→ None(도착) 또는 정지 사유. 각 명령 0이 아니면 그 자리에서 멈춤(바퀴만 움직였고 팔 0)."""
    for cmd in first_view_cmds():
        log(dict(event='first_view', cmd=cmd))
        out = ''
        try:
            res = runner(cmd, capture=True)
            rc, out = res if isinstance(res, tuple) else (res, '')
        except KeyboardInterrupt:
            rc = 130
        log(dict(event='first_view_end', cmd=cmd, rc=rc, **parse_first_view_out(out)))
        if rc != 0:
            return f'처음 보기 자리 이동 중 종료 {rc}({STOP_NOTES.get(rc, "모르는 코드") if rc != 255 else "ssh 끊김"})'
    return None


def parse_state(out):
    """PI_STATE_CMD 출력 → (sha dict, bin_tags dict 또는 None)."""
    head, _, tail = (out or '').partition(TAGS_MARK)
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


def pi_state(reader):
    """→ (sha_ok, confirmed, note). 읽기 실패·불일치·표 모양 틀림은 모두 sha_ok False(fail-closed)."""
    try:
        out = reader()
    except Exception as e:      # noqa: BLE001
        return False, False, f'Pi 상태 읽기 실패: {e}'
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


def run_mission(items, runner, log, max_carry=1.5, clock=time.time, state_reader=None, report_reader=None,
                ask=None, yolo=False, max_items=None, first_view=False, mem=None):
    """runner(cmd) -> 종료 코드. 한 번에 하나, stop/unknown이면 남은 물품은 실행하지 않는다.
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
    results = []
    stopped = None
    placed = set()
    if first_view:
        if state_reader is not None:
            ok, _, note = pi_state(state_reader)
            log(dict(event='pi_state', item='first_view', ok=ok, note=note))
            stopped = None if ok else note
        if not stopped:
            stopped = run_first_view(runner, log)
    for i, (item, ori) in enumerate(items):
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
        cmd = pi_command(item, ori, max_carry, yolo=bool(yolo), mem=mem, mem_kinds=items)
        t0 = clock()
        log(dict(event='start', item=item, orientation=ori, cmd=cmd, confusable_on_floor=[c[0] for c in conf], t=t0))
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
        results.append(rec)
        log(dict(event='end', **rec))
        if kind == 'done':
            placed.add(item)
        if kind in ('stop', 'unknown'):
            stopped = f'종료 {rc}: {note}'
    by = lambda s: [r['item'] for r in results if r['status'] == s]  # noqa: E731
    summary = dict(placed=by('done'), skipped=by('skip'), refused=by('refused_not_approved'),
                   refused_confusable=by('refused_confusable'), not_run=by('not_run'),
                   unknown_robot_state=by('unknown'), stopped=stopped, results=results)
    log(dict(event='summary', **summary))
    return summary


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
    p.add_argument('--bin-max-carry', type=float, default=1.5)
    p.add_argument('--yolo', dest='yolo', action='store_true', default=True,
                   help='search_spin --yolo(찾기 확인) — 기본 켬(사용자 12-11). PC에서 yolo_item/run_node.sh가 떠 있어야 함')
    p.add_argument('--no-yolo', dest='yolo', action='store_false', help='YOLO 끔 — 그때 높이가 겹치는 물품은 헷갈림 거절(바퀴·팔 0)')
    p.add_argument('--no-mem', action='store_true', help='ROAM-SEARCH-01 (a) 기억 표 끔(물품 실행마다 search_spin --mem 안 줌 → 전과 같음)')
    p.add_argument('--first-view', action='store_true', help='첫 물품 전 출발점 → 세 수거함 보기 자리(FIRSTBIN-NAV-01)')
    p.add_argument('--run', action='store_true', help='실제 Pi 실행(없으면 dry: 명령만 출력)')
    p.add_argument('--pi', default=os.environ.get('P3_PI', PI_DEFAULT))
    a = p.parse_args(argv)
    items = parse_items(a.items)
    if not a.run:
        if a.first_view:
            for c in first_view_cmds():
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
    out = OUT_ROOT / stamp
    out.mkdir(parents=True, exist_ok=False)
    f = open(out / 'mission.jsonl', 'x', buffering=1)

    def log(rec):
        f.write(json.dumps(rec, ensure_ascii=False) + '\n')
        print('[mission]', json.dumps(rec, ensure_ascii=False), flush=True)
    try:
        s = run_mission(items, ssh_runner(a.pi), log, a.bin_max_carry, state_reader=reader,
                        report_reader=ssh_reader(a.pi, PI_LAST_REPORT_CMD), ask=ask, yolo=a.yolo,
                        max_items=len(items) if conf else RUN_MAX_ITEMS_UNCONFIRMED, first_view=a.first_view,
                        mem=None if a.no_mem else mem_path(stamp))
    finally:
        f.close()
    return 0 if not s['stopped'] else 1


if __name__ == '__main__':
    sys.exit(main())
