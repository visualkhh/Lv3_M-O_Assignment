#!/usr/bin/env python3
"""YOLO-ITEM-01 평가 (prereg = artifacts/yolo_item_v1/FROZEN.json, 계획 7a4ae8d5, Lv3 조건부 승인 Y1·Y2·Q2·Q3).
하위 명령 (각 1회, run_eval.sh로 실행):
  tau   검증 자료(dataset/images/val: O·C2·C3·S)에서만 τ를 정함 → tau.json·val_preds.jsonl (덮어쓰기 금지)
  eb    tau.json 고정 뒤 EB(실제 찾기 장면)·A5·A6 평가 → eb_preds.jsonl·results.json·RESULTS.md (덮어쓰기 금지)
판정은 EB-360(실제 360) 기준. EB-480c(480→360 변환)는 따로 보고만.
"""
import argparse, hashlib, json, os, sys, time
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import yolo_item_data as D  # noqa: E402

OUT = D.OUT
W, H = D.W, D.H
COKE = 0
DEV = os.environ.get('YOLO_ITEM_DEVICE', '0')   # 시험용으로만 cpu
TAUS = [round(0.05 + 0.01 * k, 2) for k in range(91)]


# --- 순수 계산(시험 대상) ------------------------------------------------------------------------
def iou(a, b):
    return D.iou(a, b)


def read_gt(txt):
    out = []
    for l in Path(txt).read_text().splitlines():
        if l.strip():
            c, cx, cy, w, h = map(float, l.split())
            out.append((int(c), (cx - w / 2) * W, (cy - h / 2) * H, (cx + w / 2) * W, (cy + h / 2) * H))
    return out


def match(gt, preds, tau):
    """클래스별 탐욕 매칭(IoU≥0.5). 반환: tp[c], fp[c], fn[c] (길이 5 목록)"""
    nc = len(D.CLASSES)
    tp, fp, fn = [0] * nc, [0] * nc, [0] * nc
    for c in range(nc):
        g = [x[1:] for x in gt if x[0] == c]
        p = sorted([x for x in preds if x[0] == c and x[1] >= tau], key=lambda x: -x[1])
        used = [False] * len(g)
        for q in p:
            best, bi = 0.0, -1
            for i, gb in enumerate(g):
                if not used[i]:
                    v = iou(q[2:], gb)
                    if v > best:
                        best, bi = v, i
            if best >= 0.5:
                used[bi] = True
                tp[c] += 1
            else:
                fp[c] += 1
        fn[c] += used.count(False)
    return tp, fp, fn


def f1s(items, tau):
    """items: [(gt, preds)] → 클래스별 (P, R, F1)"""
    nc = len(D.CLASSES)
    T, F, N = [0] * nc, [0] * nc, [0] * nc
    for gt, pr in items:
        tp, fp, fn = match(gt, pr, tau)
        for c in range(nc):
            T[c] += tp[c]; F[c] += fp[c]; N[c] += fn[c]
    out = []
    for c in range(nc):
        p = T[c] / (T[c] + F[c]) if T[c] + F[c] else 0.
        r = T[c] / (T[c] + N[c]) if T[c] + N[c] else 0.
        out.append((p, r, 2 * p * r / (p + r) if p + r else 0.))
    return out


def pick_tau(items):
    """prereg: conf 0.05~0.95(0.01 간격) 중 클래스별 F1 평균이 최대인 하나(같으면 낮은 τ)."""
    best, bt = -1., None
    curve = []
    for t in TAUS:
        m = float(np.mean([x[2] for x in f1s(items, t)]))
        curve.append((t, round(m, 4)))
        if m > best + 1e-12:
            best, bt = m, t
    return bt, best, curve


def cell_rc(name):
    return 'ABCDEFGH'.index(name[0]), int(name[1]) - 1


def hit(preds, cells, tau):
    """EB present 장: coke 검출(conf≥τ) 상자 중심 칸이 라벨 칸 또는 이웃 1칸 안이면 True."""
    lab = [cell_rc(c) for c in cells]
    for c, s, x0, y0, x1, y1 in preds:
        if c != COKE or s < tau:
            continue
        col = min(7, max(0, int(((x0 + x1) / 2) // 80)))
        row = min(5, max(0, int(((y0 + y1) / 2) // 60)))
        if any(abs(col - lc) <= 1 and abs(row - lr) <= 1 for lc, lr in lab):
            return True
    return False


def eb_metrics(rows, tau):
    """rows: [dict(label, cells, preds, res, phase)] (unsure 포함 가능) → A1~A4 수치"""
    pres = [r for r in rows if r['label'] in ('whole', 'top_cut', 'side_cut')]
    absn = [r for r in rows if r['label'] == 'absent']
    top = [r for r in pres if r['label'] == 'top_cut']
    h = lambda L: sum(hit(r['preds'], r['cells'], tau) for r in L)
    anyd = lambda r: any(p[1] >= tau for p in r['preds'])
    other = lambda r: any(p[1] >= tau and p[0] != COKE for p in r['preds'])
    m = dict(n=len(rows), n_present=len(pres), n_absent=len(absn), n_top_cut=len(top),
             n_unsure=sum(r['label'] == 'unsure' for r in rows),
             A1_recall=h(pres) / len(pres) if pres else None,
             A2_top_cut_recall=h(top) / len(top) if top else None,
             A3_absent_any_det=sum(anyd(r) for r in absn) / len(absn) if absn else None,
             A4_present_other_cls=sum(other(r) for r in pres) / len(pres) if pres else None)
    by = {}
    for k in ('whole', 'top_cut', 'side_cut'):
        L = [r for r in pres if r['label'] == k]
        by[k] = dict(n=len(L), recall=h(L) / len(L) if L else None)
    m['by_label'] = by
    ph = {}
    for r in pres:
        ph.setdefault(r.get('phase') or '?', []).append(r)
    m['by_phase'] = {k: dict(n=len(L), recall=h(L) / len(L)) for k, L in ph.items()}
    return m


def judge(m360, a5, a6_ms):
    ok = dict(A1=m360['A1_recall'] is not None and m360['A1_recall'] >= 0.90,
              A2=(m360['n_top_cut'] >= 10 and m360['A2_top_cut_recall'] >= 0.80),
              A3=m360['A3_absent_any_det'] is not None and m360['A3_absent_any_det'] <= 0.05,
              A4=m360['A4_present_other_cls'] is not None and m360['A4_present_other_cls'] <= 0.05,
              A5=all(v is not None and v >= 0.90 for v in a5.values()),
              A6=a6_ms <= 30.0)
    if m360['n_top_cut'] < 10:
        ok['A2_note'] = '근거 부족(top_cut < 10)'
    return ok, all(v for k, v in ok.items() if not k.endswith('_note'))


# --- 모델 실행 --------------------------------------------------------------------------------
def load_model():
    assert os.environ.get('YOLO_OFFLINE') == '1', 'YOLO_OFFLINE=1 필요(run_eval.sh)'
    from ultralytics import YOLO
    return YOLO(str(OUT / 'train/weights/best.pt'))


def run(model, imgs):
    """imgs: numpy BGR 목록 → [(cls, conf, x0,y0,x1,y1)] 목록"""
    out = []
    for k in range(0, len(imgs), 16):
        for r in model.predict(imgs[k:k + 16], imgsz=640, conf=0.01, iou=0.7, verbose=False, device=DEV):
            b = r.boxes
            out.append([(int(c), float(s), *map(float, xy)) for c, s, xy in
                        zip(b.cls.tolist(), b.conf.tolist(), b.xyxy.tolist())])
    return out


def sha(p):
    return hashlib.sha256(Path(p).read_bytes()).hexdigest()


def cmd_tau(a):
    import cv2
    f = OUT / 'tau.json'
    if f.exists():
        sys.exit('멈춤: tau.json 이미 있음')
    fz = json.loads((OUT / 'FROZEN.json').read_text())
    vi = sorted((OUT / 'dataset/images/val').glob('*.jpg'))
    model = load_model()
    preds = run(model, [cv2.imread(str(p)) for p in vi])
    items = []
    with open(OUT / 'val_preds.jsonl', 'w') as fo:
        for p, pr in zip(vi, preds):
            gt = read_gt(OUT / 'dataset/labels/val' / (p.stem + '.txt'))
            items.append((gt, pr))
            fo.write(json.dumps(dict(name=p.name, gt=gt, preds=pr)) + '\n')
    t, m, curve = pick_tau(items)
    body = dict(tau=t, mean_f1=round(m, 4), per_class=[dict(zip(('P', 'R', 'F1'), map(lambda v: round(v, 4), x)))
                                                       for x in f1s(items, t)],
                n_val=len(vi), rule=fz['prereg']['tau_rule'], best_sha256=sha(OUT / 'train/weights/best.pt'),
                val_preds_sha256=sha(OUT / 'val_preds.jsonl'), eb_seen=False, curve=curve)
    f.write_text(json.dumps(body, ensure_ascii=False, indent=1))
    print('τ =', t, '평균 F1', round(m, 4))


def a5_from_val(tau):
    rows = [json.loads(l) for l in (OUT / 'val_preds.jsonl').read_text().splitlines()]
    items = [([tuple(g) for g in r['gt']], [tuple(p) for p in r['preds']]) for r in rows
             if not r['name'].startswith('S_')]
    pr = f1s(items, tau)
    a5 = {D.CLASSES[c]: (pr[c][1] if any(g[0] == c for it in items for g in it[0]) else None) for c in range(len(D.CLASSES))}
    # 혼동표: 실제 상자(gt)마다 IoU≥0.5로 겹친 conf≥τ 검출 중 conf 최대의 클래스(없으면 '놓침')
    conf = {}
    for gt, prd in items:
        for g in gt:
            cand = [p for p in prd if p[1] >= tau and iou(p[2:], g[1:]) >= 0.5]
            k = D.CLASSES[max(cand, key=lambda p: p[1])[0]] if cand else '놓침'
            conf.setdefault(D.CLASSES[g[0]], {}).setdefault(k, 0)
            conf[D.CLASSES[g[0]]][k] += 1
    return a5, conf, {D.CLASSES[c]: dict(P=round(pr[c][0], 4), R=round(pr[c][1], 4), F1=round(pr[c][2], 4)) for c in range(5)}


def cmd_eb(a):
    import cv2
    rf = OUT / 'results.json'
    if rf.exists():
        sys.exit('멈춤: results.json 이미 있음(평가 1회)')
    tj = json.loads((OUT / 'tau.json').read_text())
    tau = tj['tau']
    fz = json.loads((OUT / 'FROZEN.json').read_text())
    if sha(OUT / 'eb_labels_v1.jsonl') != fz['eb_labels_sha256'] or sha(OUT / 'train/weights/best.pt') != tj['best_sha256']:
        sys.exit('멈춤: EB 라벨 또는 모델 SHA가 고정값과 다름')
    L = json.loads((OUT / 'eb_list_v1.json').read_text())['items']
    lab = [json.loads(l) for l in (OUT / 'eb_labels_v1.jsonl').read_text().splitlines()]
    model = load_model()
    imgs = [D.to360(cv2.imread(str(D.ART / e['rgb']))) for e in L]
    preds = run(model, imgs)
    rows = []
    with open(OUT / 'eb_preds.jsonl', 'w') as fo:
        for e, l, pr in zip(L, lab, preds):
            r = dict(id=e['id'], key=e['key'], res=e['res'], phase=e.get('phase'), label=l['label'], cells=l['cells'], preds=pr)
            rows.append(r)
            fo.write(json.dumps(r, ensure_ascii=False) + '\n')
    m360 = eb_metrics([r for r in rows if r['res'] == 360], tau)
    m480 = eb_metrics([r for r in rows if r['res'] == 480], tau)
    a5, conf, prc = a5_from_val(tau)
    # A6: EB-360 사진 1장씩, 예열 10번 뒤 100번
    e360 = [im for im, e in zip(imgs, L) if e['res'] == 360]
    for k in range(10):
        model.predict(e360[k % len(e360)], imgsz=640, conf=0.01, verbose=False, device=DEV)
    ts, sp = [], []
    for k in range(100):
        t0 = time.perf_counter()
        r = model.predict(e360[k % len(e360)], imgsz=640, conf=0.01, verbose=False, device=DEV)[0]
        ts.append((time.perf_counter() - t0) * 1000)
        sp.append(sum(r.speed.values()))
    a6 = dict(wall_ms_mean=round(float(np.mean(ts)), 2), wall_ms_p95=round(float(np.percentile(ts, 95)), 2),
              ultralytics_speed_ms_mean=round(float(np.mean(sp)), 2))
    ok, adopt = judge(m360, a5, a6['wall_ms_mean'])
    man = json.loads((OUT / 'MANIFEST.json').read_text())
    res = dict(tau=tau, EB_360=m360, EB_480c_report_only=m480, A5_val_recall=a5, val_per_class=prc, confusion_val=conf,
               A6=a6, pass_=ok, adopt=adopt, label_source='Claude 육안(사용자 검토 아님) — eb_sheets/ 접촉 시트 14장',
               split=dict(train=man['totals']['train'], val=man['totals']['val'], val_percent=man['val_percent'],
                          eb='EB 222장은 학습·검증·합성·τ에 안 씀(평가 전용)'),
               sha=dict(frozen=sha(OUT / 'FROZEN.json'), tau=sha(OUT / 'tau.json'), eb_preds=sha(OUT / 'eb_preds.jsonl'),
                        best=tj['best_sha256'], tool=sha(__file__)))
    rf.write_text(json.dumps(res, ensure_ascii=False, indent=1))
    write_md(res)
    print(json.dumps(dict(tau=tau, pass_=ok, adopt=adopt, A1=m360['A1_recall'], A3=m360['A3_absent_any_det'], A5=a5, A6=a6),
                     ensure_ascii=False))


def pct(v):
    return '—' if v is None else '%.3f' % v


def write_md(r):
    m, n = r['EB_360'], r['EB_480c_report_only']
    L = ['# YOLO-ITEM-01 결과 (평가 1회)', '',
         '- 채택: **%s** (A1~A6 모두 만족해야 채택, 아니면 사용자 결정대로 M3)' % ('예' if r['adopt'] else '아니오'),
         '- τ = %.2f (검증 자료로만, EB 보기 전 고정)' % r['tau'],
         '- 자료 나누기: 학습 %d / 검증 %d (검증 %.1f%%), EB 222장은 평가 전용' % (r['split']['train'], r['split']['val'], r['split']['val_percent']),
         '- 라벨 출처: %s, unsure 제외 %d장(EB-480c)' % (r['label_source'], n['n_unsure']), '',
         '| 기준 | 값 | 통과 |', '|---|---|---|',
         '| A1 EB-360 코크 재현율 ≥ .90 (present %d) | %s | %s |' % (m['n_present'], pct(m['A1_recall']), r['pass_']['A1']),
         '| A2 EB-360 top_cut 재현율 ≥ .80 (top_cut %d) | %s | %s |' % (m['n_top_cut'], pct(m['A2_top_cut_recall']), r['pass_']['A2']),
         '| A3 EB-360 absent 검출 ≤ .05 (absent %d) | %s | %s |' % (m['n_absent'], pct(m['A3_absent_any_det']), r['pass_']['A3']),
         '| A4 EB-360 다른 클래스 검출 ≤ .05 | %s | %s |' % (pct(m['A4_present_other_cls']), r['pass_']['A4']),
         '| A5 원주·찌그러짐 val 클래스별 재현율 ≥ .90 | %s | %s |' % (', '.join('%s %s' % (k, pct(v)) for k, v in r['A5_val_recall'].items()), r['pass_']['A5']),
         '| A6 PC 추론 ≤ 30 ms | %.1f ms (p95 %.1f) | %s |' % (r['A6']['wall_ms_mean'], r['A6']['wall_ms_p95'], r['pass_']['A6']), '',
         '## EB-480c (480→360 변환, 보고만)',
         '- present %d · 재현율 %s · top_cut %s · absent 검출 %s · 다른 클래스 %s' % (
             n['n_present'], pct(n['A1_recall']), pct(n['A2_top_cut_recall']), pct(n['A3_absent_any_det']), pct(n['A4_present_other_cls'])),
         '- 라벨별: ' + ', '.join('%s %d장 %s' % (k, v['n'], pct(v['recall'])) for k, v in n['by_label'].items()),
         '- 단계별: ' + ', '.join('%s %d장 %s' % (k, v['n'], pct(v['recall'])) for k, v in n['by_phase'].items()), '',
         '## 검증 혼동표 (원주·찌그러짐 val, IoU≥.5)']
    for g, d in r['confusion_val'].items():
        L.append('- %s → %s' % (g, ', '.join('%s %d' % kv for kv in sorted(d.items(), key=lambda kv: -kv[1]))))
    (OUT / 'RESULTS.md').write_text('\n'.join(L) + '\n')


def main():
    ap = argparse.ArgumentParser()
    sp = ap.add_subparsers(dest='cmd', required=True)
    sp.add_parser('tau')
    sp.add_parser('eb')
    a = ap.parse_args()
    dict(tau=cmd_tau, eb=cmd_eb)[a.cmd](a)


if __name__ == '__main__':
    main()
