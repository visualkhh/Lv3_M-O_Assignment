#!/usr/bin/env python3
"""VLA-SKILL-V2 평가(Lv3 조건부 승인): YOLO 인식 줄(종류·자세)이 실물 사진에서 맞나. 각 1회.
select → (Claude 육안: 집을 물품 없는 장) → freeze(prereg) → run(YOLO 1회) → report.
- 물품 장: 원주 index_v1c_360 val에서 V1 prereg 60장 뺀 나머지, 6칸 × 10(seed 1, 초코 누움 narrow 5 + wide 5).
- 없는 장: 자동 교사 search 장에서 V1 후보 40 뺀 새 후보 40(seed 1) → Claude 육안 '집을 물품 없음'(방해물 있어도 됨) 뽑은 순서 앞 20.
- 정면 자세 실물(기술 통계): 자동 교사 '다시 재기 전 접근'·remeasure 장(물품·자세는 회차 기록) 최대 100장(seed 1).
- 문턱(Claude 제안값): 자세 = 정한 장 정답률 ≥ .95·칸마다 ≥ .90 → ori_from_yolo. 장면·찾기 회전 기본 켬 제안 = 종류 재현율 ≥ .95·없는 장 거짓 ≤ .05.
"""
import collections, hashlib, json, pathlib, random, sys, time

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import vla_skill_v2 as V  # noqa: E402

ROOT = V.ROOT
ART = ROOT / 'artifacts'
OUT = ART / 'vla_skill_v2/eval'
V1PRE = ART / 'vla_skill_v1/eval/prereg.json'
V1CAND = ART / 'vla_skill_v1/eval/candidates.json'
O_INDEX = ART / 'orbit_train_v1_360/index_v1c_360.jsonl'
O_ROOT = ART / 'orbit_real_v1_360'
AT_ROOT = ART / 'auto_teach_data'
CELLS = [('coke250', 'standing', None), ('coke250', 'lying', None),
         ('pokeball_soda220_label', 'standing', None), ('pokeball_soda220_label', 'lying', None),
         ('chocoemong190_choco', 'standing', None), ('chocoemong190_choco', 'lying', 'lying_narrow'), ('chocoemong190_choco', 'lying', 'lying_wide')]
THR_ORI_ALL, THR_ORI_CELL, THR_KIND, THR_FALSE = 0.95, 0.90, 0.95, 0.05


def sha(p):
    return hashlib.sha256(pathlib.Path(p).read_bytes()).hexdigest()


def select():
    OUT.mkdir(parents=True, exist_ok=True)
    assert not (OUT / 'candidates.json').exists(), 'select는 1회만'
    used = {it['path'] for it in json.loads(V1PRE.read_text())['items']}
    v1neg = set(json.loads(V1CAND.read_text())['neg_candidates'])
    rng = random.Random(1)
    rows = [json.loads(l) for l in O_INDEX.read_text().splitlines()]
    items = []
    for item, ori, lab in CELLS:
        label = f'{item}|{lab or ori}'
        pool = sorted([r for r in rows if r['split'] == 'val' and r['label'] == label and str(O_ROOT / r['rgb']) not in used], key=lambda r: r['rgb'])
        for r in rng.sample(pool, 5 if lab else 10):
            items.append(dict(path=str(O_ROOT / r['rgb']), item=item, ori=ori, cell=f'{item}|{ori}', label=r['label']))
    cand, front = [], []
    for f in sorted(AT_ROOT.glob('*/ep_*/approach/frames.jsonl')):
        ep = f.parent / 'episode.json'
        info = json.loads(ep.read_text()) if ep.exists() else {}
        for l in f.read_text().splitlines():
            r = json.loads(l)
            p = f.parent / 'frames' / f'{r["i"]:06d}.jpg'
            if not p.exists():
                continue
            if r.get('stage') == 'search' and str(p) not in v1neg:
                cand.append(str(p))
            if r.get('stage') in ('drive:다시 재기 전 접근', 'remeasure') and info.get('item') in V.ORI_T and info.get('orientation') in ('standing', 'lying'):
                front.append(dict(path=str(p), item=info['item'], ori=info['orientation'], stage=r['stage']))
    neg = rng.sample(sorted(cand), 40)
    front = rng.sample(sorted(front, key=lambda x: x['path']), min(100, len(front)))
    (OUT / 'candidates.json').write_text(json.dumps(dict(items=items, neg_candidates=neg, front=front), ensure_ascii=False, indent=1))
    import cv2, numpy as np
    tiles = []
    for k, p in enumerate(neg):
        im = cv2.resize(cv2.imread(p), (320, 180))
        cv2.putText(im, str(k), (5, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 255, 255), 2)
        tiles.append(im)
    for g in range(0, 40, 20):
        cv2.imwrite(str(OUT / f'neg_sheet_{g // 20}.jpg'), np.vstack([np.hstack(tiles[g + i:g + i + 4]) for i in range(0, 20, 4)]))
    print(f'물품 장 {len(items)}, 없는 장 후보 {len(neg)}, 정면 실물 {len(front)}(항목 {collections.Counter((x["item"], x["ori"]) for x in front)})')


def freeze(empty_idx):
    assert not (OUT / 'prereg.json').exists(), 'freeze는 1회만'
    c = json.loads((OUT / 'candidates.json').read_text())
    eye = [int(x) for x in empty_idx.split(',') if x.strip()]
    neg = [c['neg_candidates'][k] for k in sorted(eye)][:20]
    assert len(neg) == 20, len(neg)
    pre = dict(task='VLA-SKILL-V2 eval', when=time.strftime('%Y-%m-%dT%H:%M:%S'),
               code_sha={f: sha(HERE / f) for f in ('vla_skill_v2.py', 'yolo_see.py', 'eval_vla_v2.py', 'test_vla_skill_v2.py')},
               yolo_weights_sha=sha(V.ROOT / 'artifacts/yolo_item_v1/train/weights/best.pt'), tau=0.62,
               ori_t=V.ORI_T, band=V.BAND, edge=V.EDGE, fit_sha=sha(ART / 'vla_skill_v2/fit_train_yolo.json'),
               items=[dict(it, sha256=sha(it['path'])) for it in c['items']],
               neg=[dict(path=p, sha256=sha(p)) for p in neg], eye_empty_idx=sorted(eye),
               neg_rule='V1 후보 40 뺀 search 장 새 후보 40(seed 1) 중 Claude 육안 집을 물품(콜라·페트·초코에몽) 없음 — 방해물 있어도 됨, 번호 순 앞 20. YOLO 결과는 안 보고 고름',
               front=[dict(f, sha256=sha(f['path'])) for f in c['front']],
               thresholds=dict(ori_all=THR_ORI_ALL, ori_cell=THR_ORI_CELL, kind_recall=THR_KIND, neg_false=THR_FALSE,
                               note='모두 Claude 제안값(Lv3 승인). 칸 10장 → .90 = 9/10 이상. 원주 사진 기준'),
               notes=['물품 장은 YOLO-ITEM-01 val(τ 고르기)에 쓴 장 → 종류 재현율이 낙관적일 수 있음',
                      '자세 비율 기준은 원주 카메라 각도(train, YOLO 상자)에서 정함 → 미션 정면 자세는 각도·거리가 달라 비율이 바뀜. front는 기술 통계',
                      '자세 정답률은 정한 장(모름 아님)만, 정한 비율은 따로 보고',
                      '원주 360 사진은 640×480을 줄이고 좌우에 회색 띠(x<80, x>560)를 둔 것 — 가장자리 규칙은 화면 0/640 기준'])
    (OUT / 'prereg.json').write_text(json.dumps(pre, ensure_ascii=False, indent=1))
    print('prereg', sha(OUT / 'prereg.json')[:8])


def run():
    pre = json.loads((OUT / 'prereg.json').read_text())
    assert not (OUT / 'raw.jsonl').exists(), 'run은 1회만'
    for it in pre['items'] + pre['neg'] + pre['front']:
        assert sha(it['path']) == it['sha256'], it['path']
    y = V.YoloProc()
    with open(OUT / 'raw.jsonl', 'x') as f:
        for kind, lst in (('item', pre['items']), ('neg', pre['neg']), ('front', pre['front'])):
            for it in lst:
                res = y(it['path'])
                seen, line = V.describe(res) if 'error' not in res else ([], None)
                f.write(json.dumps(dict(set=kind, path=it['path'], res=res, seen=seen, line=line), ensure_ascii=False) + '\n')
    y.close()
    print('run 끝')


def report():
    pre = json.loads((OUT / 'prereg.json').read_text())
    R = [json.loads(l) for l in (OUT / 'raw.jsonl').read_text().splitlines()]
    truth = {it['path']: it for it in pre['items'] + pre['front']}
    cell = collections.defaultdict(lambda: dict(n=0, kind=0, decided=0, ori=0))
    for r in R:
        if r['set'] != 'item':
            continue
        t = truth[r['path']]
        c = cell[t['cell']]
        c['n'] += 1
        same = [s for s in r['seen'] if s['item'] == t['item']]
        if same:
            c['kind'] += 1
            if len(same) == 1 and same[0]['orientation']:
                c['decided'] += 1
                c['ori'] += same[0]['orientation'] == t['ori']
    tot = {k: sum(c[k] for c in cell.values()) for k in ('n', 'kind', 'decided', 'ori')}
    cells = {k: dict(v, kind_recall=round(v['kind'] / v['n'], 3), decided_frac=round(v['decided'] / v['n'], 3),
                     ori_acc=round(v['ori'] / v['decided'], 3) if v['decided'] else None) for k, v in sorted(cell.items())}
    ori_all = tot['ori'] / tot['decided'] if tot['decided'] else 0.0
    neg = [r for r in R if r['set'] == 'neg']
    neg_false = sum(1 for r in neg if r['seen']) / len(neg)
    fr = collections.defaultdict(lambda: dict(n=0, seen=0, standing=0, lying=0, unknown=0, ratios=[]))
    for r in R:
        if r['set'] != 'front':
            continue
        t = truth[r['path']]
        g = fr[f'{t["item"]}|{t["ori"]}']
        g['n'] += 1
        same = [s for s in r['seen'] if s['item'] == t['item']]
        if same:
            s = max(same, key=lambda s: s['conf'])
            g['seen'] += 1
            g[s['orientation'] or 'unknown'] += 1
            if s['ratio']:
                g['ratios'].append(s['ratio'])
    import numpy as np
    front = {k: dict({x: v[x] for x in ('n', 'seen', 'standing', 'lying', 'unknown')},
                     ratio_p10_med_p90=[round(float(np.percentile(v['ratios'], q)), 2) for q in (10, 50, 90)] if v['ratios'] else None,
                     orbit_t=V.ORI_T.get(k.split('|')[0])) for k, v in sorted(fr.items())}
    ms = sorted(r['res'].get('ms', 0) for r in R)
    ori_pass = ori_all >= THR_ORI_ALL and all(v['ori_acc'] is not None and v['ori_acc'] >= THR_ORI_CELL for v in cells.values())
    kind_recall = tot['kind'] / tot['n']
    scene_ok = kind_recall >= THR_KIND and neg_false <= THR_FALSE
    res = dict(n_items=tot['n'], kind_recall=round(kind_recall, 3), decided_frac=round(tot['decided'] / tot['n'], 3), ori_acc_decided=round(ori_all, 3),
               cells=cells, neg_n=len(neg), neg_false=round(neg_false, 3), yolo_ms_p50=ms[len(ms) // 2], yolo_ms_p90=ms[int(.9 * len(ms))],
               front_descriptive=front, ori_from_yolo=ori_pass, scene_turn_default_on_proposal=scene_ok,
               thresholds=pre['thresholds'], notes=pre['notes'], prereg_sha=sha(OUT / 'prereg.json'), raw_sha=sha(OUT / 'raw.jsonl'))
    (OUT / 'results.json').write_text(json.dumps(res, ensure_ascii=False, indent=1))
    (OUT / 'gate.json').write_text(json.dumps(dict(ori_from_yolo=ori_pass, results_sha=sha(OUT / 'results.json'),
                                                   note='VLA-SKILL-V2 평가 문턱(Claude 제안값) 결과, 원주 사진 기준'), ensure_ascii=False))
    print(json.dumps(res, ensure_ascii=False, indent=1))


if __name__ == '__main__':
    {'select': select, 'run': run, 'report': report}.get(sys.argv[1], lambda: freeze(sys.argv[2]))()
