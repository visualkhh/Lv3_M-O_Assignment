#!/usr/bin/env python3
"""YOLO-ITEM-01 자료 도구 (계획 lessons/13-react/YOLO_ITEM_PLAN_20261210.md 7a4ae8d5).
Lv3 조건부 승인(12-10 밤): Y1 EB 누출 차단(EB 회차·같은 시각대 launch는 배경에서 뺌, 목록 SHA·겹침 0 시험),
Y2 학습·평가 중 Ollama 모델 내림(run_train.sh가 확인), Q2·Q3 EB 라벨·배경 선별은 Claude 육안(접촉 시트 남김).
사용자 12-10 밤: "모든사진을 학습용으로 넣지말고 몇%는 검증용으로 빼둬" → train/val 비율을 MANIFEST에 숫자로 남김.

하위 명령 (각 1회, 결과 폴더 artifacts/yolo_item_v1):
  eb-sheets      평가 EB 표본(회차별 3장마다 1장) 목록 + 접촉 시트(8x6 격자, 칸 이름 A1..H6)
  bg-sheets      배경 후보(Y1 제외 뒤) 목록 + 접촉 시트
  eb-labels F    Claude 육안 라벨 글(F)을 eb_labels_v1.jsonl로 (형식: "id:w C4" "id:t D1" "id:s A3" "id:a" "id:u")
  bg-labels F    배경 선별 글(F, 물품이 보이는 id를 공백으로)을 bg_labels_v1.jsonl로
  freeze         EB·BG 목록/라벨 SHA 고정 + 겹침 0 검사 + prereg(A1~A6·τ 규칙) → FROZEN.json (덮어쓰기 금지)
  build          YOLO 자료(train/val, 합성 포함) 1회 → dataset/ + MANIFEST.json (덮어쓰기 금지)
"""
import argparse, hashlib, json, math, random, re, sys
from pathlib import Path

import numpy as np
import cv2

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[2]
ART = REPO / 'artifacts'
OUT = ART / 'yolo_item_v1'
W, H = 640, 360
GREY = (114, 114, 114)

CLASSES = ['coke250', 'pokeball_soda220_label', 'pokeball_soda220_nolabel', 'chocoemong190_choco', 'chocoemong190_matcha']

# --- 자료 출처 -------------------------------------------------------------------------------
O_INDEX = ART / 'orbit_train_v1_360/index_v1c_360.jsonl'          # 원주 360 변환본, 사용자 검토 상자
O_ROOT = ART / 'orbit_real_v1_360'
C2_INDEX = ART / 'crushed_index_v2_360/index_crushed_v2_360.jsonl'  # 12-09 찌그러짐 변환본(final ff56d779)
C2_ROOT = ART / 'orbit_multi_v1_360'
C2_SPLIT = ART / 'crushed_e3_v1/CRUSHED_E3_SPLIT_v1.json'           # E3 분할 5a374255 그대로
C3_INDEX = ART / 'crushed_index_v3_360/index_crushed_v3_360.jsonl'  # 12-10 실제 360, review ok만
C3_ROOT = ART / 'orbit_multi_360'
C3_SEED_TAG = 'YOLO_ITEM_v1|'                                       # C3 각도 묶음(18°x2 + 6° 틈) 새 seed

# 평가 EB = 실제 찾기 장면(학습·합성·τ에 안 씀). (폴더, 원본 해상도)
EB_EPS = [('auto_teach_data/20261210T191729/ep_001', 360), ('auto_teach_data/20261210T191729/ep_002', 360),
          ('auto_teach_data/run_1210/ep_190911', 480), ('auto_teach_data/run_1210/ep_194610', 480)]
EB_STRIDE = 3
# Y1: EB 회차 시각(12-10 19:09~19:46) 앞뒤 60분 안의 사진이 하나라도 있는 launch 폴더는 통째로 뺀다. auto_teach_data 전체도 뺀다.
EB_WINDOW = ('2612101809', '2612102046')
BG_SOURCES = ['pi_backup_20261210/pick_demos', 'demo_photos']

SYN_TRAIN, SYN_VAL, SYN_NEG = 3000, 300, 0.10
TOP_CUT_P, SIDE_CUT_P = 0.30, 0.10
SCALE = (0.30, 1.25)
SEED = 'YOLO_ITEM_v1'


def sha_file(p):
    return hashlib.sha256(Path(p).read_bytes()).hexdigest()


def sha_obj(o):
    return hashlib.sha256(json.dumps(o, sort_keys=True, ensure_ascii=False).encode()).hexdigest()


def rng_for(tag):
    return random.Random(int(hashlib.sha256((SEED + '|' + tag).encode()).hexdigest()[:16], 16))


def cls_of(item):
    for i, c in enumerate(CLASSES):
        if item == c or item.startswith(c + '_crushed'):
            return i
    raise ValueError('모르는 물품 %r' % item)


def to360(img):
    """640x480 → 640x360: orbit_convert_360.py와 같음(0.75 BOX 축소, x 80 회색 띠)."""
    if img.shape[:2] == (H, W):
        return img
    assert img.shape[:2] == (480, 640), img.shape
    c = np.full((H, W, 3), GREY, np.uint8)
    c[:, 80:560] = cv2.resize(img, (480, 360), interpolation=cv2.INTER_AREA)
    return c


def crop360(img):
    """640x480 → 640x360 가운데 세로 자르기(띠 없는 배경용)."""
    if img.shape[:2] == (H, W):
        return img
    return img[60:420].copy()


# --- C3 각도 묶음(crushed_e3_split_v1과 같은 규칙, 새 seed) -------------------------------------
def c3_blocks(lap):
    rnd = random.Random(int(hashlib.sha256((C3_SEED_TAG + lap).encode()).hexdigest()[:16], 16))
    a1 = rnd.randrange(360)
    a2 = (a1 + 180 + rnd.randrange(-30, 31)) % 360
    return [[a1, (a1 + 18) % 360], [a2, (a2 + 18) % 360]]


def block_label(angle_deg, bl):
    az = abs(angle_deg) % 360.
    d = [(az - a) % 360. for a, _ in bl]
    if any(x < 18 for x in d):
        return 'val'
    if any(x < 24 or x >= 354. for x in d):
        return 'gap'
    return 'train'


def load_rows():
    """학습·검증 행: (source, split, rgb_path, depth_path, cls, box[x,y,w,h], converted)"""
    out = []
    for l in O_INDEX.read_text().splitlines():
        r = json.loads(l)
        if r.get('split') in ('train', 'val') and r.get('box') and not r.get('occluded'):
            out.append(dict(src='O', split=r['split'], rgb=str(O_ROOT / r['rgb']), depth=str(O_ROOT / r['depth']),
                            cls=cls_of(r['item']), box=list(r['box']), lap=r['lap'], conv=True))
    sp = json.loads(C2_SPLIT.read_text())['laps']
    for l in C2_INDEX.read_text().splitlines():
        r = json.loads(l)
        if r.get('review') != 'ok' or not r.get('box') or r['lap'] not in sp:
            continue
        s = block_label(r['angle_deg'], sp[r['lap']]['blocks_az_deg'])
        if s in ('train', 'val'):
            out.append(dict(src='C2', split=s, rgb=str(C2_ROOT / r['rgb']), depth=str(C2_ROOT / r['depth']),
                            cls=cls_of(r['item']), box=list(r['box']), lap=r['lap'], conv=True))
    for l in C3_INDEX.read_text().splitlines():
        r = json.loads(l)
        if r.get('review') != 'ok' or not r.get('box'):
            continue
        s = block_label(r['angle_deg'], c3_blocks(r['lap']))
        if s in ('train', 'val'):
            out.append(dict(src='C3', split=s, rgb=str(C3_ROOT / r['rgb']), depth=str(C3_ROOT / r['depth']),
                            cls=cls_of(r['item']), box=list(r['box']), lap=r['lap'], conv=False))
    return out


# --- EB ----------------------------------------------------------------------------------
def eb_list():
    L = []
    for ep, res in EB_EPS:
        d = ART / ep / 'approach'
        for l in (d / 'frames.jsonl').read_text().splitlines():
            r = json.loads(l)
            i = int(r['i'])
            if i % EB_STRIDE:
                continue
            p = d / 'frames' / ('%06d.jpg' % i)
            if p.exists():
                L.append(dict(key='%s#%06d' % (ep, i), rgb=str(p.relative_to(ART)), res=res, stage=r.get('stage'),
                              phase=r.get('phase')))
    for n, e in enumerate(L):
        e['id'] = n
    return L


def grid_thumb(img, tw, th, title, grid=True):
    t = cv2.resize(img, (tw, th), interpolation=cv2.INTER_AREA)
    if grid:
        for k in range(1, 8):
            x = int(k * tw / 8); cv2.line(t, (x, 0), (x, th), (0, 255, 255), 1)
        for k in range(1, 6):
            y = int(k * th / 6); cv2.line(t, (0, y), (tw, y), (0, 255, 255), 1)
        for k in range(8):
            cv2.putText(t, 'ABCDEFGH'[k], (int((k + .4) * tw / 8), 12), cv2.FONT_HERSHEY_SIMPLEX, .4, (0, 255, 255), 1)
        for k in range(6):
            cv2.putText(t, str(k + 1), (2, int((k + .6) * th / 6)), cv2.FONT_HERSHEY_SIMPLEX, .4, (0, 255, 255), 1)
    cv2.rectangle(t, (0, th - 20), (len(title) * 10 + 6, th), (0, 0, 0), -1)
    cv2.putText(t, title, (3, th - 5), cv2.FONT_HERSHEY_SIMPLEX, .5, (255, 255, 255), 1)
    return t


def sheets(items, imgf, outdir, per_row, rows, tw, th, grid, prefix):
    outdir.mkdir(parents=True, exist_ok=True)
    per = per_row * rows
    names = []
    for s in range(0, len(items), per):
        chunk = items[s:s + per]
        sheet = np.zeros((rows * (th + 4), per_row * (tw + 4), 3), np.uint8)
        for k, e in enumerate(chunk):
            t = grid_thumb(imgf(e), tw, th, '%s%d' % (prefix, e['id']), grid)
            r, c = divmod(k, per_row)
            sheet[r * (th + 4):r * (th + 4) + th, c * (tw + 4):c * (tw + 4) + tw] = t
        n = outdir / ('%s_%03d.jpg' % (prefix, s // per))
        cv2.imwrite(str(n), sheet, [cv2.IMWRITE_JPEG_QUALITY, 88])
        names.append(n.name)
    return names


def cmd_eb_sheets(a):
    L = eb_list()
    f = OUT / 'eb_list_v1.json'
    if f.exists():
        sys.exit('멈춤: %s 이미 있음(덮어쓰기 금지)' % f)
    OUT.mkdir(parents=True, exist_ok=True)
    names = sheets(L, lambda e: to360(cv2.imread(str(ART / e['rgb']))), OUT / 'eb_sheets', 4, 4, 380, 214, True, 'eb')
    f.write_text(json.dumps(dict(rule='회차별 frames.jsonl i %% %d == 0' % EB_STRIDE, eps=EB_EPS, n=len(L), items=L,
                                 sheets=names), ensure_ascii=False, indent=1))
    print('EB %d장, 시트 %d → %s' % (len(L), len(names), f))


# --- BG ----------------------------------------------------------------------------------
STAMP = re.compile(r'_(\d{10})(?:_|\.)')


def bg_candidates():
    lo, hi = EB_WINDOW
    excluded_launch = set()
    cand = []
    root = ART / 'demo_photos'
    for lf in sorted(root.glob('launch_*')):
        st = lf.name.replace('launch_', '')[:10]
        stamps = [m.group(1) for p in lf.glob('*.jpg') for m in [STAMP.search(p.name)] if m]
        if lo <= st <= hi or any(lo <= s <= hi for s in stamps):
            excluded_launch.add(str(lf.relative_to(ART)))
            continue
        ph = sorted(p for p in lf.glob('*.jpg') if 'depth' not in p.name)
        cand += [str(p.relative_to(ART)) for p in ph[::2]]
    pd = ART / 'pi_backup_20261210/pick_demos'
    for ep in sorted(pd.glob('*/2026*')):
        fr = sorted(ep.glob('*.jpg'))
        if fr:
            cand.append(str(fr[0].relative_to(ART)))
    L = [dict(id=n, key=k) for n, k in enumerate(cand)]
    return L, sorted(excluded_launch)


def cmd_bg_sheets(a):
    f = OUT / 'bg_list_v1.json'
    if f.exists():
        sys.exit('멈춤: %s 이미 있음(덮어쓰기 금지)' % f)
    L, ex = bg_candidates()
    OUT.mkdir(parents=True, exist_ok=True)
    names = sheets(L, lambda e: to360(cv2.imread(str(ART / e['key']))), OUT / 'bg_sheets', 5, 4, 320, 180, False, 'bg')
    f.write_text(json.dumps(dict(rule='demo_photos 각 launch의 rgb 2장마다 1장 + pick_demos 회차 첫 장; Y1 제외 launch는 뺌',
                                 eb_window=EB_WINDOW, excluded_launch=ex, n=len(L), items=L, sheets=names),
                            ensure_ascii=False, indent=1))
    print('BG 후보 %d장(제외 launch %d), 시트 %d → %s' % (len(L), len(ex), len(names), f))


# --- 라벨 글 → jsonl -------------------------------------------------------------------------
EB_TOK = re.compile(r'^(\d+):([wtsau])$')
CELL = re.compile(r'^[A-H][1-6]$')
KIND = dict(w='whole', t='top_cut', s='side_cut', a='absent', u='unsure')


def parse_eb_text(text, n):
    lab = {}
    toks = text.split()
    k = 0
    while k < len(toks):
        m = EB_TOK.match(toks[k])
        if not m:
            raise ValueError('EB 라벨 형식 오류: %r' % toks[k])
        i, kd = int(m.group(1)), KIND[m.group(2)]
        k += 1
        cells = []
        while k < len(toks) and CELL.match(toks[k]):
            cells.append(toks[k]); k += 1
        if kd in ('whole', 'top_cut', 'side_cut') and not cells:
            raise ValueError('present인데 칸 없음: id %d' % i)
        if kd in ('absent', 'unsure') and cells:
            raise ValueError('absent/unsure인데 칸 있음: id %d' % i)
        if i in lab or not 0 <= i < n:
            raise ValueError('id 중복/범위 밖: %d' % i)
        lab[i] = dict(id=i, label=kd, cells=cells)
    if len(lab) != n:
        raise ValueError('라벨 수 %d ≠ EB %d (빠진 id %s)' % (len(lab), n, sorted(set(range(n)) - set(lab))[:10]))
    return [lab[i] for i in range(n)]


def cmd_eb_labels(a):
    L = json.loads((OUT / 'eb_list_v1.json').read_text())
    f = OUT / 'eb_labels_v1.jsonl'
    if f.exists():
        sys.exit('멈춤: %s 이미 있음' % f)
    lab = parse_eb_text(Path(a.file).read_text(), L['n'])
    for e, r in zip(L['items'], lab):
        r['key'] = e['key']; r['res'] = e['res']; r['source'] = 'Claude 육안(사용자 검토 아님)'
    f.write_text(''.join(json.dumps(r, ensure_ascii=False) + '\n' for r in lab))
    c = {}
    for r in lab:
        c[r['label']] = c.get(r['label'], 0) + 1
    print('EB 라벨', c, '→', f)


def cmd_bg_labels(a):
    L = json.loads((OUT / 'bg_list_v1.json').read_text())
    f = OUT / 'bg_labels_v1.jsonl'
    if f.exists():
        sys.exit('멈춤: %s 이미 있음' % f)
    bad = set(int(x) for x in Path(a.file).read_text().split())
    if any(not 0 <= b < L['n'] for b in bad):
        raise ValueError('BG id 범위 밖')
    rows = [dict(id=e['id'], key=e['key'], ok=e['id'] not in bad, source='Claude 육안') for e in L['items']]
    f.write_text(''.join(json.dumps(r, ensure_ascii=False) + '\n' for r in rows))
    print('BG 사용 %d / 뺌 %d → %s' % (sum(r['ok'] for r in rows), len(bad), f))


# --- freeze --------------------------------------------------------------------------------
PREREG = dict(
    plan='lessons/13-react/YOLO_ITEM_PLAN_20261210.md 7a4ae8d5', lv3='YOLO-ITEM-01 조건부 승인 Y1·Y2·Q2·Q3 (12-10 밤)',
    tau_rule='검증(dataset/images/val: O-val·C2-val·C3-val·S-val)에서만, conf 0.05~0.95 0.01 간격, 클래스별 F1(IoU≥0.5)의 평균이 최대인 하나의 τ. EB 보기 전에 tau.json 고정',
    hit_rule='EB present 장: coke250 검출(conf≥τ)의 상자 중심이 라벨 칸 또는 그 이웃 1칸(8x6 격자) 안이면 맞음. EB에는 깊이 상자(box_ok)가 없어 IoU 판정은 쓰지 않음',
    criteria=dict(A1='EB-360 present(whole+top_cut+side_cut) 코크 재현율 ≥ 0.90',
                  A2='EB-360 top_cut 재현율 ≥ 0.80 (top_cut < 10장이면 EB-480c와 합쳐 보고, 판정은 근거 부족)',
                  A3='EB-360 absent 장 중 어떤 클래스든 conf≥τ 검출이 있는 비율 ≤ 0.05',
                  A4='EB-360 present 장 중 코크 아닌 클래스 conf≥τ 검출이 있는 비율 ≤ 0.05',
                  A5='O-val·C2-val·C3-val 클래스별 재현율(맞는 클래스·IoU≥0.5·conf≥τ) ≥ 0.90',
                  A6='PC 추론 평균 ≤ 30 ms/장 (RTX 5060, imgsz 640, 예열 뒤 100장)'),
    adopt='A1~A6 모두 만족이면 채택. 아니면 사용자 결정대로 M3. 결과 뒤 기준 변경 없음',
    report_only='EB-480c(480→360 변환분) 수치, 혼동표, 잘림별 재현율, mAP50',
    train=dict(weights='yolo11n.pt', imgsz=640, epochs=80, patience=20, batch=16, workers=4, seed=0, close_mosaic=10))


def cmd_freeze(a):
    f = OUT / 'FROZEN.json'
    if f.exists():
        sys.exit('멈춤: %s 이미 있음(덮어쓰기 금지)' % f)
    eb = [json.loads(l) for l in (OUT / 'eb_labels_v1.jsonl').read_text().splitlines()]
    bg = [json.loads(l) for l in (OUT / 'bg_labels_v1.jsonl').read_text().splitlines()]
    ov = overlap(eb, bg)
    if ov:
        sys.exit('멈춤: EB·BG 겹침 %s' % ov[:5])
    body = dict(eb_list_sha256=sha_file(OUT / 'eb_list_v1.json'), eb_labels_sha256=sha_file(OUT / 'eb_labels_v1.jsonl'),
                bg_list_sha256=sha_file(OUT / 'bg_list_v1.json'), bg_labels_sha256=sha_file(OUT / 'bg_labels_v1.jsonl'),
                tool_sha256=sha_file(__file__), overlap=0, prereg=PREREG, prereg_sha256=sha_obj(PREREG))
    f.write_text(json.dumps(body, ensure_ascii=False, indent=1))
    print('고정 →', f, sha_file(f)[:8])


def overlap(eb, bg):
    """Y1: BG가 EB 회차 폴더·auto_teach_data·EB 시각대 launch에 있으면 겹침."""
    lo, hi = EB_WINDOW
    eb_dirs = set(k['key'].split('#')[0] for k in eb)
    bad = []
    for r in bg:
        k = r['key']
        if not r.get('ok', True):
            continue
        if k.startswith('auto_teach_data/') or any(k.startswith(d) for d in eb_dirs):
            bad.append(k); continue
        m = STAMP.search(Path(k).name)
        lf = re.search(r'launch_(\d{10})', k)
        if (m and lo <= m.group(1) <= hi) or (lf and lo <= lf.group(1) <= hi):
            bad.append(k)
    return bad


# --- 조각(cutout) ---------------------------------------------------------------------------
def cutout(rgb, depth, box):
    """상자 안 물품 RGBA. 깊이가 있으면 GrabCut 깊이 힌트, 없으면 상자 GrabCut. 실패 None."""
    x, y, w, h = [int(v) for v in box]
    p = 4
    x0, y0, x1, y1 = max(0, x - p), max(0, y - p), min(rgb.shape[1], x + w + p), min(rgb.shape[0], y + h + p)
    crop = rgb[y0:y1, x0:x1].copy()
    if crop.shape[0] < 12 or crop.shape[1] < 12:
        return None
    m = np.full(crop.shape[:2], cv2.GC_PR_BGD, np.uint8)
    m[y - y0:y - y0 + h, x - x0:x - x0 + w] = cv2.GC_PR_FGD
    if depth is not None:
        d = depth[y0:y1, x0:x1].astype(np.float32)
        cy0, cy1, cx0, cx1 = y - y0 + h // 3, y - y0 + 2 * h // 3, x - x0 + w // 3, x - x0 + 2 * w // 3
        cz = d[cy0:cy1, cx0:cx1]
        v = cz[cz > 0]
        if v.size > 10:
            dobj = float(np.median(v))
            m[(d > 0) & (d > dobj + 80)] = cv2.GC_PR_BGD            # 물품보다 8 cm 넘게 먼 곳(뒤 바닥) = 배경 쪽
            m[cy0:cy1, cx0:cx1][(cz > 0) & (np.abs(cz - dobj) < 25)] = cv2.GC_FGD   # 가운데 1/3에서 물품 깊이 ±2.5 cm = 물품
    m[:2, :] = cv2.GC_BGD
    m[-2:, :] = cv2.GC_BGD
    m[:, :2] = cv2.GC_BGD
    m[:, -2:] = cv2.GC_BGD
    try:
        bgd, fgd = np.zeros((1, 65), np.float64), np.zeros((1, 65), np.float64)
        cv2.grabCut(crop, m, None, bgd, fgd, 3, cv2.GC_INIT_WITH_MASK)
    except cv2.error:
        return None
    fg = ((m == cv2.GC_FGD) | (m == cv2.GC_PR_FGD)).astype(np.uint8)
    n, lab, st, _ = cv2.connectedComponentsWithStats(fg)
    if n <= 1:
        return None
    big = 1 + int(np.argmax(st[1:, cv2.CC_STAT_AREA]))
    fg = (lab == big).astype(np.uint8)
    frac = fg[y - y0:y - y0 + h, x - x0:x - x0 + w].mean()
    if not 0.25 <= frac <= 0.97:
        return None
    ys, xs = np.where(fg)
    a0, a1, b0, b1 = ys.min(), ys.max() + 1, xs.min(), xs.max() + 1
    rgba = np.dstack([crop, fg * 255])[a0:a1, b0:b1]
    return rgba


# --- 붙이기 -------------------------------------------------------------------------------
def iou(a, b):
    ix = max(0, min(a[2], b[2]) - max(a[0], b[0])); iy = max(0, min(a[3], b[3]) - max(a[1], b[1]))
    u = (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - ix * iy
    return ix * iy / u if u > 0 else 0.


def place(rng, cw, ch, mode):
    """붙일 왼쪽 위 (x, y). mode: top(위 20~60% 잘림)·side(옆 20~60% 잘림)·in(화면 안)."""
    if mode == 'top':
        return rng.randint(0, max(0, W - cw)), -int(round(rng.uniform(0.2, 0.6) * ch))
    if mode == 'side':
        out = int(round(rng.uniform(0.2, 0.6) * cw))
        x = -out if rng.random() < 0.5 else W - cw + out
        return x, rng.randint(0, max(0, H - ch))
    return rng.randint(0, max(0, W - cw)), rng.randint(0, max(0, H - ch))


def paste(bg, rgba, x, y, rng):
    """알파 블렌딩(가장자리 3 px 흐림, 밝기 ±15% 맞춤). 보이는 상자 [x0,y0,x1,y1] 또는 None."""
    ch, cw = rgba.shape[:2]
    X0, Y0, X1, Y1 = max(0, x), max(0, y), min(W, x + cw), min(H, y + ch)
    if X1 - X0 < 4 or Y1 - Y0 < 4:
        return None
    a = cv2.GaussianBlur(rgba[:, :, 3].astype(np.float32) / 255., (5, 5), 1.0)
    sub_a = a[Y0 - y:Y1 - y, X0 - x:X1 - x]
    vis = sub_a > 0.5
    if vis.sum() < 0.25 * (rgba[:, :, 3] > 127).sum() or vis.sum() < 30:
        return None
    fg = rgba[Y0 - y:Y1 - y, X0 - x:X1 - x, :3].astype(np.float32)
    region = bg[Y0:Y1, X0:X1].astype(np.float32)
    mf = fg[vis].mean() + 1e-3
    mb = region.mean() + 1e-3
    g = float(np.clip(mb / mf, 0.85, 1.15)) if rng.random() < 0.5 else 1.0
    fg = np.clip(fg * g, 0, 255)
    bg[Y0:Y1, X0:X1] = (region * (1 - sub_a[..., None]) + fg * sub_a[..., None]).astype(np.uint8)
    ys, xs = np.where(vis)
    return [X0 + xs.min(), Y0 + ys.min(), X0 + xs.max() + 1, Y0 + ys.max() + 1]


def synth_one(rng, bg, pool):
    """bg(640x360)에 pool[cls] 조각 0~3개. (이미지, [(cls, x0,y0,x1,y1)])"""
    img = bg.copy()
    if rng.random() < SYN_NEG:
        return img, []
    k = rng.choices([1, 2, 3], [.5, .3, .2])[0]
    boxes = []
    for _ in range(k):
        for _try in range(10):
            c = rng.randrange(len(CLASSES))
            if not pool.get(c):
                continue
            rgba = pool[c][rng.randrange(len(pool[c]))]
            s = rng.uniform(*SCALE)
            cw, ch = max(4, int(rgba.shape[1] * s)), max(4, int(rgba.shape[0] * s))
            r2 = cv2.resize(rgba, (cw, ch), interpolation=cv2.INTER_AREA if s < 1 else cv2.INTER_LINEAR)
            u = rng.random()
            mode = 'top' if u < TOP_CUT_P else ('side' if u < TOP_CUT_P + SIDE_CUT_P else 'in')
            x, y = place(rng, cw, ch, mode)
            vb = [max(0, x), max(0, y), min(W, x + cw), min(H, y + ch)]
            if any(iou(vb, b[1:]) >= 0.3 for b in boxes):
                continue
            b = paste(img, r2, x, y, rng)
            if b is None:
                continue
            boxes.append((c, *b))
            break
    return img, boxes


def band_shift(img, box, ox):
    """변환본(x 80~560 내용)의 회색 띠 위치를 바꿈: 내용을 x=ox에 다시 놓고 상자도 옮김."""
    c = np.full_like(img, GREY)
    c[:, ox:ox + 480] = img[:, 80:560]
    x, y, w, h = box
    return c, [x - 80 + ox, y, w, h]


def yolo_line(c, x0, y0, x1, y1):
    x0, y0, x1, y1 = max(0, x0), max(0, y0), min(W, x1), min(H, y1)
    return '%d %.6f %.6f %.6f %.6f' % (c, (x0 + x1) / 2 / W, (y0 + y1) / 2 / H, (x1 - x0) / W, (y1 - y0) / H)


def cmd_build(a):
    fz = json.loads((OUT / 'FROZEN.json').read_text())
    ds = OUT / 'dataset'
    if (OUT / 'MANIFEST.json').exists() or ds.exists():
        sys.exit('멈춤: dataset 이미 있음(1회만)')
    rows = load_rows()
    bg = [json.loads(l) for l in (OUT / 'bg_labels_v1.jsonl').read_text().splitlines()]
    eb = [json.loads(l) for l in (OUT / 'eb_labels_v1.jsonl').read_text().splitlines()]
    if overlap(eb, bg):
        sys.exit('멈춤: EB·BG 겹침')
    bg = [r for r in bg if r['ok']]
    rb = rng_for('bg_split')
    bg_split = {r['key']: ('val' if rb.random() < 0.15 else 'train') for r in bg}
    for s in ('train', 'val'):
        (ds / 'images' / s).mkdir(parents=True, exist_ok=True)
        (ds / 'labels' / s).mkdir(parents=True, exist_ok=True)
    counts = {}
    files = []

    def put(split, name, img, lines, src):
        p = ds / 'images' / split / (name + '.jpg')
        cv2.imwrite(str(p), img, [cv2.IMWRITE_JPEG_QUALITY, 95])
        (ds / 'labels' / split / (name + '.txt')).write_text(''.join(l + '\n' for l in lines))
        counts.setdefault(src, {}).setdefault(split, 0)
        counts[src][split] += 1
        files.append(p)

    rr = rng_for('band')
    for n, r in enumerate(rows):
        img = cv2.imread(r['rgb'])
        if img is None or img.shape[:2] != (H, W):
            sys.exit('멈춤: 사진 읽기 실패 %s' % r['rgb'])
        box = r['box']
        if r['conv'] and r['split'] == 'train' and rr.random() < 0.5:
            img, box = band_shift(img, box, rr.randint(0, 160))
        x, y, w, h = box
        put(r['split'], '%s_%05d' % (r['src'], n), img, [yolo_line(r['cls'], x, y, x + w, y + h)], r['src'])
    # 조각: train 행 4장마다 1장, val 행 2장마다 1장(조각 출처 분리)
    pools = {'train': {}, 'val': {}}
    nc = {'train': [0, 0], 'val': [0, 0]}
    for n, r in enumerate(rows):
        if n % (4 if r['split'] == 'train' else 2):
            continue
        img = cv2.imread(r['rgb'])
        dep = cv2.imread(r['depth'], cv2.IMREAD_UNCHANGED) if Path(r['depth']).exists() else None
        c = cutout(img, dep, r['box'])
        nc[r['split']][c is None] += 1
        if c is not None:
            pools[r['split']].setdefault(r['cls'], []).append(c)
    bgs = {'train': [], 'val': []}
    for r in bg:
        im = cv2.imread(str(ART / r['key']))
        if im is None:
            continue
        bgs[bg_split[r['key']]].append(im)
    for split, N in (('train', SYN_TRAIN), ('val', SYN_VAL)):
        rs = rng_for('synth_' + split)
        for k in range(N):
            src = bgs[split][rs.randrange(len(bgs[split]))]
            if src.shape[:2] == (480, 640):
                if rs.random() < 0.5:
                    b = crop360(src)
                else:
                    b, _ = band_shift(to360(src), [80, 0, 1, 1], rs.randint(0, 160))
            else:
                b = src
            img, boxes = synth_one(rs, b, pools[split])
            put(split, 'S_%s_%05d' % (split, k), img, [yolo_line(*bx) for bx in boxes], 'S')
    (ds / 'data.yaml').write_text('path: %s\ntrain: images/train\nval: images/val\nnames:\n%s' % (
        ds, ''.join('  %d: %s\n' % (i, c) for i, c in enumerate(CLASSES))))
    tot = {s: sum(v.get(s, 0) for v in counts.values()) for s in ('train', 'val')}
    h = hashlib.sha256()
    for p in sorted(files):
        h.update(p.name.encode()); h.update(sha_file(p).encode())
    man = dict(frozen_sha256=sha_file(OUT / 'FROZEN.json'), tool_sha256=sha_file(__file__), classes=CLASSES, counts=counts,
               totals=tot, val_percent=round(100. * tot['val'] / (tot['train'] + tot['val']), 1),
               cutouts={s: {CLASSES[c]: len(v) for c, v in pools[s].items()} for s in pools}, cutout_fail=nc,
               bg=dict(train=len(bgs['train']), val=len(bgs['val'])), images_sha256=h.hexdigest(),
               index_sha256=dict(O=sha_file(O_INDEX), C2=sha_file(C2_INDEX), C2_split=sha_file(C2_SPLIT), C3=sha_file(C3_INDEX)),
               eb_note='EB(실제 찾기 장면)는 학습·검증·합성·τ에 쓰지 않음 — 평가 전용 100%')
    (OUT / 'MANIFEST.json').write_text(json.dumps(man, ensure_ascii=False, indent=1))
    print(json.dumps(dict(totals=tot, val_percent=man['val_percent'], counts=counts, cutouts=man['cutouts'], bg=man['bg']),
                     ensure_ascii=False))


def main():
    ap = argparse.ArgumentParser()
    sp = ap.add_subparsers(dest='cmd', required=True)
    for c in ('eb-sheets', 'bg-sheets', 'freeze', 'build'):
        sp.add_parser(c)
    for c in ('eb-labels', 'bg-labels'):
        sp.add_parser(c).add_argument('file')
    a = ap.parse_args()
    dict(**{'eb-sheets': cmd_eb_sheets, 'bg-sheets': cmd_bg_sheets, 'eb-labels': cmd_eb_labels, 'bg-labels': cmd_bg_labels,
            'freeze': cmd_freeze, 'build': cmd_build})[a.cmd](a)


if __name__ == '__main__':
    main()
