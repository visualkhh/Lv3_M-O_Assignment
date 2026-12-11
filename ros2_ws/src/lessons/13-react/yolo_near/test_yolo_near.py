#!/usr/bin/env python3
"""YOLO-NEAR-01 N0 도구 시험. 메모리 상한 안에서:
  systemd-run --user --scope -q -p MemoryMax=3G -p CPUQuota=400% timeout 1800 python3 lessons/13-react/yolo_near/test_yolo_near.py
"""
import json, math, os, shutil, sys, tempfile
from pathlib import Path
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE)); sys.path.insert(0, str(HERE.parent))
import yolo_near_extract as Y   # noqa: E402

FAIL = []
def ok(c, m):
    print(('PASS ' if c else 'FAIL ') + m); (None if c else FAIL.append(m))

ATD = Y.ART / 'auto_teach_data'
SESS = [ATD / '20261210T191729', ATD / '20261210T205842', ATD / '20261210T205910', ATD / 'run_1210']
SRC_EP = ATD / 'run_1210/ep_202247/approach'          # EB 아닌 성공 회차(480)
TMP = Path(tempfile.mkdtemp(prefix='yn_test_', dir=os.environ.get('TMPDIR', '/tmp')))


def fake_ep(root, name, n_near=4, src=SRC_EP):
    """src 회차의 가까운 장 n_near개 + 먼 장 2개만 담은 작은 회차."""
    fr = [json.loads(l) for l in (src / 'frames.jsonl').read_text().splitlines() if l.strip()]
    near = [r for r in fr if r.get('phase') in Y.NEAR_PHASES and r.get('stage') == 'remeasure'][:n_near]
    far = [r for r in fr if r.get('phase') not in Y.NEAR_PHASES][:2]
    d = root / name / 'approach'; (d / 'frames').mkdir(parents=True)
    shutil.copy(src / 'episode.json', d / 'episode.json')
    for r in far + near:
        for suf in ('.jpg', '_depth.png'):
            p = src / 'frames' / f"{int(r['i']):06d}{suf}"
            if p.exists():
                shutil.copy(p, d / 'frames' / p.name)
    (d / 'frames.jsonl').write_text(''.join(json.dumps(r, ensure_ascii=False) + '\n' for r in far + near))
    return d, near


try:
    eb = json.loads(Y.EB_LIST.read_text())
    fz = json.loads(Y.EB_FROZEN.read_text())
    eb_eps = {os.path.realpath(Y.ART / e[0]) for e in eb['eps']}

    # G1 EB 목록 SHA = FROZEN, 막기 집합 크기
    eps, pics = Y.eb_guard()
    ok(Y.sha(Y.EB_LIST) == fz['eb_list_sha256'] and len(pics) == eb['n'] == 222 and len(eps) == 4, f'G1 EB 목록 = FROZEN, 사진 {len(pics)}·회차 {len(eps)}')

    # G2 EB 목록이 바뀌면 멈춤
    bad = TMP / 'eb_bad.json'; bad.write_text(Y.EB_LIST.read_text().replace('"n": 222', '"n": 221'))
    old = Y.EB_LIST; Y.EB_LIST = bad
    try:
        Y.eb_guard(); ok(False, 'G2 바뀐 EB 목록인데 안 멈춤')
    except Y.Stop as e:
        ok('FROZEN' in str(e), f'G2 바뀐 EB 목록 → 멈춤({e})')
    finally:
        Y.EB_LIST = old

    # G3 EB 사진을 복사해 넣은 회차 → 멈춤, 아무것도 안 씀
    s3 = TMP / 's3'; d3, near3 = fake_ep(s3, 'ep_x')
    ebp = Y.ART / eb['items'][0]['rgb']
    shutil.copy(ebp, d3 / 'frames' / f"{int(near3[1]['i']):06d}.jpg")
    out3 = TMP / 'out3'
    try:
        Y.extract([str(s3)], out3); ok(False, 'G3 EB 복사 사진인데 안 멈춤')
    except Y.Stop as e:
        ok('EB' in str(e) and not out3.exists(), f'G3 EB 복사 사진 → 멈춤·출력 없음({str(e)[:40]}…)')

    # G4 같은 사진이 두 회차에 → 멈춤
    s4 = TMP / 's4'; d4a, n4 = fake_ep(s4, 'ep_a'); d4b, _ = fake_ep(s4, 'ep_b')
    out4 = TMP / 'out4'
    try:
        Y.extract([str(s4)], out4); ok(False, 'G4 두 회차 같은 사진인데 안 멈춤')
    except Y.Stop as e:
        ok('두 회차' in str(e) and not out4.exists(), 'G4 두 회차 같은 사진 → 멈춤·출력 없음')

    # G5 EB 출처 회차 폴더를 세션으로 줘도 통째로 빠짐(심볼릭 링크로 다른 이름 줘도)
    s5 = TMP / 's5'; s5.mkdir()
    src_eb = sorted(eb_eps)[0]
    os.symlink(src_eb, s5 / 'ep_link')
    out5 = TMP / 'out5'
    rows5, man5 = Y.extract([str(s5)], out5)
    ok(len(rows5) == 0 and any('EB' in x['why'] for x in man5['skipped']), f'G5 EB 회차(링크 이름) 통째로 빠짐 — 장 {len(rows5)}')

    # R1 회차 안 같은 사진은 한 장만 남기고 기록
    s6 = TMP / 's6'; d6, n6 = fake_ep(s6, 'ep_r')
    shutil.copy(d6 / 'frames' / f"{int(n6[0]['i']):06d}.jpg", d6 / 'frames' / f"{int(n6[1]['i']):06d}.jpg")
    rows6, man6 = Y.extract([str(s6)], TMP / 'out6')
    ok(man6['repeats'] == 1 and len(rows6) == len(n6) - 1, f"R1 회차 안 같은 사진 1장 빠짐(repeats {man6['repeats']}, 장 {len(rows6)})")

    # P1 투영: 카메라가 odom +x를 봄(광학 z=x, x=−y, y=−z), 원기둥 (1,0) 높이 0~.1 반지름 .05
    T = np.array([[0, 0, 1, 0], [-1, 0, 0, 0], [0, -1, 0, 0.0], [0, 0, 0, 1.0]])
    K = [500, 0, 320, 0, 500, 240, 0, 0, 1]
    b, cut = Y.cylinder_box(T, K, 640, 480, 1.0, 0.0, 0.0, 0.1, 0.05)
    cx = b[0] + b[2] / 2
    ok(abs(cx - 320) <= 1 and abs(b[1] - (240 - 500 * 0.1 / 0.95)) <= 2 and abs(b[1] + b[3] - 240) <= 1 and abs(b[2] - 2 * 500 * 0.05 / 1.0) <= 3 and not cut,
       f'P1 원기둥 투영 상자 {b}')
    b2, cut2 = Y.cylinder_box(T, K, 640, 480, 1.0, 0.64, 0.0, 0.1, 0.05)   # 가운데 u≈0 → 반쯤 걸침
    ok(b2 is not None and cut2 and b2[0] == 0, f'P2 화면 왼쪽에 걸친 원기둥 → cut, 상자 {b2}')
    b4, cut4 = Y.cylinder_box(T, K, 640, 480, 1.0, 0.7, 0.0, 0.1, 0.05)
    ok(b4 is None and cut4, 'P4 화면 왼쪽 밖 원기둥 → 상자 없음')
    b3, cut3 = Y.cylinder_box(T, K, 640, 480, -1.0, 0.0, 0.0, 0.1, 0.05)
    ok(b3 is None and cut3, 'P3 카메라 뒤 원기둥 → 상자 없음')

    # 실제 회차 한 번
    outR = TMP / 'outR'
    rows, man = Y.extract([str(s) for s in SESS], outR)
    keys = [r['key'] for r in rows]
    ok(len(rows) > 300 and len(set(keys)) == len(keys), f'A1 실제 회차 장 {len(rows)}, key 겹침 없음')
    ok(not any(os.path.realpath(Y.ART / r['ep']) in eb_eps for r in rows), 'A2 EB 출처 회차 장 0')
    ok(sum(1 for x in man['skipped'] if 'EB' in x['why']) == 4, 'A3 EB 회차 4개 모두 skipped 기록')
    ok(not any(r['rgb_sha256'] in pics for r in rows) and all(Y.sha(Y.ART / r['rgb']) == r['rgb_sha256'] for r in rows[::25]), 'A4 사진 SHA가 EB와 안 겹침·기록 SHA 맞음')
    ok(all(r['phase'] in Y.NEAR_PHASES for r in rows), 'A5 가까운 단계(approach·precise·carry)만')
    held = [r for r in rows if r['phase'] == 'carry' or r['stage'] in Y.HELD_STAGES]
    ok(all(r['box_auto_src'] == 'geom_held_loose' or r['box_auto'] is None for r in held), f'A6 들림 장 {len(held)} = 매단 원기둥 상자')
    fail_ep = [r for r in held if r['ep'].endswith('20261210T205910/ep_001')]
    ok(fail_ep and all(r['box_auto'] is None and '빈손' in (r['box_why'] or '') for r in fail_ep), f'A7 빈손 회차 들림 장 {len(fail_ep)} → 상자 없음')
    ok(sum(man['counts'].values()) == man['n'] == len(rows) and man['eb_list_sha256'] == fz['eb_list_sha256'], 'A8 MANIFEST 수·EB SHA')
    ok(all(r['review'] == 'pending_user' for r in rows) and 'split' not in rows[0], 'A9 모든 장 검토 전(학습 금지)·검증 나누기 안 함(N2)')
    dep = [r for r in rows if r['box_auto_src'] == 'depth']
    ok(len(dep) >= 50, f'A10 깊이 후보 상자 {len(dep)}장(다시 재기 ROI)')
    ok(len(list((outR / 'sheets').glob('near_*.jpg'))) == math.ceil(len(rows) / 12), 'A11 시트 수 = ⌈장/12⌉')

    # V1 검토 도구: EB·사진 확인 뒤 360·480 따로 띄울 행
    import yolo_near_review as RV
    for res in (360, 480):
        Tm = RV.setup(res, outR)
        n = sum(r['res'] == res for r in rows)
        ok(len(Tm.ROWS) == n and Tm.RV == outR / 'review' and ('height="540"' in Tm.PAGE) == (res == 360), f'V1 검토 {res}p 행 {len(Tm.ROWS)}')
        Tm.PAGE = Tm.PAGE.replace('height="540"', 'height="720"').replace('640*S,360*S', '640*S,480*S')   # 다음 setup 위해 원래대로
    # V2 초안 뒤 사진이 바뀌면 검토 안 띄움
    dr = outR / 'draft_near_v1.jsonl'; L = dr.read_text().splitlines(); r0 = json.loads(L[0]); r0['rgb_sha256'] = '0' * 64
    dr.write_text('\n'.join([json.dumps(r0, ensure_ascii=False)] + L[1:]) + '\n')
    try:
        RV.setup(r0['res'], outR); ok(False, 'V2 사진 SHA 다른데 띄움')
    except Y.Stop as e:
        ok('바뀜' in str(e), 'V2 사진 SHA 다르면 검토 멈춤')
finally:
    shutil.rmtree(TMP, ignore_errors=True)

print('ALL PASS' if not FAIL else f'실패 {len(FAIL)}: {FAIL}')
sys.exit(1 if FAIL else 0)
