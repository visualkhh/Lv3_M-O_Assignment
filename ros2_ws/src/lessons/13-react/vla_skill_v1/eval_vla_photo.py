#!/usr/bin/env python3
"""VLA-SKILL-V1 평가(Lv3 조건부 승인): 실물 D435 사진에서 VLM(gemma4:e4b)이 물품 종류·자세를 얼마나 맞히나.
단계(각 1회): select → (Claude 육안: 물품 없는 장) → freeze(prereg 고정) → run(VLM 1회, GPU 단독) → yolo(기술 통계) → report.
- 물품 장: orbit_train_v1_360/index_v1c_360.jsonl val, 6칸 × 10장(seed 0). 640×360(운영 카메라 크기).
  칸: coke250 세움·누움, pokeball_soda220_label 세움·누움, chocoemong190_choco 세움·누움(lying_narrow 5 + lying_wide 5).
- 물품 없는 장: 자동 교사 search 장 후보 40장(seed 0) → YOLO 검출 0 + Claude 육안 '비었음' → 뽑은 순서로 앞 20장.
- 프롬프트 = 운영과 같은 시스템 글(llm_mission.SYSTEM + vla_skill.PHOTO_RULES), 사용자 말 '앞에 뭐가 보여?'.
- 문턱(Claude 제안값, Lv3 Q2): 자세 정답률 ≥ .95이고 칸마다 ≥ .90(10장 중 9장 이상). 통과면 gate.json ori_from_photo=true.
"""
import base64, collections, hashlib, json, pathlib, random, sys, time

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import vla_skill as V  # noqa: E402

ROOT = V.ROOT
ART = ROOT / 'artifacts'
OUT = ART / 'vla_skill_v1/eval'
O_INDEX = ART / 'orbit_train_v1_360/index_v1c_360.jsonl'
O_ROOT = ART / 'orbit_real_v1_360'
AT_ROOT = ART / 'auto_teach_data'
CELLS = [('coke250', 'standing', None), ('coke250', 'lying', None),
         ('pokeball_soda220_label', 'standing', None), ('pokeball_soda220_label', 'lying', None),
         ('chocoemong190_choco', 'standing', None), ('chocoemong190_choco', 'lying', 'lying_narrow'), ('chocoemong190_choco', 'lying', 'lying_wide')]
KIND_OF = {'coke250': 'can', 'pokeball_soda220_label': 'pet', 'chocoemong190_choco': 'pack'}
USER_TEXT = '앞에 뭐가 보여?'
THR_ALL, THR_CELL = 0.95, 0.90
YOLO_W = ART / 'yolo_item_v1/train/weights/best.pt'
YOLO_TAU = 0.62


def sha(p):
    return hashlib.sha256(pathlib.Path(p).read_bytes()).hexdigest()


def select():
    OUT.mkdir(parents=True, exist_ok=True)
    assert not (OUT / 'candidates.json').exists(), 'select는 1회만'
    rng = random.Random(0)
    rows = [json.loads(l) for l in O_INDEX.read_text().splitlines()]
    items = []
    for item, ori, lab in CELLS:
        label = f'{item}|{lab or ori}'
        pool = sorted([r for r in rows if r['split'] == 'val' and r['label'] == label], key=lambda r: r['rgb'])
        n = 5 if lab else 10
        for r in rng.sample(pool, n):
            items.append(dict(path=str(O_ROOT / r['rgb']), item=item, kind=KIND_OF[item], ori=ori, cell=f'{item}|{ori}', label=r['label']))
    cand = []
    for f in sorted(AT_ROOT.glob('*/ep_*/approach/frames.jsonl')):
        for l in f.read_text().splitlines():
            r = json.loads(l)
            if r.get('stage') == 'search':
                p = f.parent / 'frames' / f'{r["i"]:06d}.jpg'
                if p.exists():
                    cand.append(str(p))
    neg = rng.sample(sorted(cand), 40)
    (OUT / 'candidates.json').write_text(json.dumps(dict(items=items, neg_candidates=neg), ensure_ascii=False, indent=1))
    import cv2, numpy as np
    tiles = []
    for k, p in enumerate(neg):
        im = cv2.resize(cv2.imread(p), (320, 180))
        cv2.putText(im, str(k), (5, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 255, 255), 2)
        tiles.append(im)
    for g in range(0, 40, 20):
        rows_ = [np.hstack(tiles[g + i:g + i + 4]) for i in range(0, 20, 4)]
        cv2.imwrite(str(OUT / f'neg_sheet_{g // 20}.jpg'), np.vstack(rows_))
    print(f'물품 장 {len(items)}, 없는 장 후보 {len(neg)} → neg_sheet_0/1.jpg 육안 확인 뒤 freeze')


def yolo_dets(paths):
    import subprocess
    code = ("import sys,json\nfrom ultralytics import YOLO\nm=YOLO(sys.argv[1])\n"
            "for p in sys.argv[3:]:\n r=m.predict(p,conf=float(sys.argv[2]),device='cpu',verbose=False)[0]\n"
            " print(json.dumps([[r.names[int(c)],round(float(s),3)] for c,s in zip(r.boxes.cls,r.boxes.conf)]))\n")
    out = subprocess.run([str(pathlib.Path.home() / 'yolo-venv/bin/python'), '-c', code, str(YOLO_W), str(YOLO_TAU)] + list(paths),
                         capture_output=True, text=True, check=True, env=dict(__import__('os').environ, YOLO_OFFLINE='1')).stdout
    return [json.loads(l) for l in out.strip().splitlines()]


def freeze(empty_idx):
    """empty_idx: Claude가 시트에서 '물품 없음'으로 본 후보 번호들(쉼표). YOLO 0이기도 한 것만, 뽑은 순서 앞 20장."""
    assert not (OUT / 'prereg.json').exists(), 'freeze는 1회만'
    c = json.loads((OUT / 'candidates.json').read_text())
    eye = {int(x) for x in empty_idx.split(',') if x.strip()}
    dets = yolo_dets(c['neg_candidates'])
    neg = [p for k, (p, d) in enumerate(zip(c['neg_candidates'], dets)) if k in eye and not d][:20]
    assert len(neg) == 20, f'없는 장 {len(neg)} < 20'
    for it in c['items']:
        it['sha256'] = sha(it['path'])
    pre = dict(task='VLA-SKILL-V1 eval', when=time.strftime('%Y-%m-%dT%H:%M:%S'), model='gemma4:e4b', think=False, temperature=0,
               system_sha=hashlib.sha256((V.L.SYSTEM + V.PHOTO_RULES).encode()).hexdigest(), user_text=USER_TEXT,
               code_sha={'vla_skill.py': sha(HERE / 'vla_skill.py'), 'eval_vla_photo.py': sha(__file__)},
               items=c['items'], neg=[dict(path=p, sha256=sha(p)) for p in neg],
               neg_rule='자동 교사 search 장 후보 40(seed 0) 중 YOLO(τ .62) 검출 0 + Claude 육안 비었음, 뽑은 순서 앞 20',
               eye_empty_idx=sorted(eye),
               metrics=dict(kind_acc='물품 장: seen에 정답 kind가 있음', ori_acc='kind 맞은 장: 그 kind seen의 자세 = 정답(둘 이상이면 틀림)',
                            false_seen='없는 장: seen이 비지 않음', latency='p50·p90 s'),
               threshold=dict(ori_all=THR_ALL, ori_cell=THR_CELL, note='Claude 제안값(Lv3 Q2 승인). 칸 10장이라 .90 = 9/10 이상. 원주 촬영 자세(.48~.53 m) 사진 기준'),
               yolo_note='물품 60장은 YOLO-ITEM-01 val(τ 고르기·A5)에 쓴 장 — 학습엔 안 들어감, YOLO 비교는 YOLO에 유리할 수 있음(기술 통계)',
               gpu='Ollama 단독(다른 GPU 계산 없을 때만 run)')
    (OUT / 'prereg.json').write_text(json.dumps(pre, ensure_ascii=False, indent=1))
    print('prereg', sha(OUT / 'prereg.json')[:8])


def ask(img_path):
    import cv2
    im = cv2.imread(img_path)
    ok, b = cv2.imencode('.jpg', im, [cv2.IMWRITE_JPEG_QUALITY, 85])
    msgs = [dict(role='system', content=V.L.SYSTEM + V.PHOTO_RULES),
            dict(role='user', content=USER_TEXT, images=[base64.b64encode(b.tobytes()).decode()])]
    t = time.time()
    raw = V.ollama_chat(msgs)
    dt = time.time() - t
    try:
        plan = json.loads(raw)
    except Exception:  # noqa: BLE001
        plan = {}
    return raw, V.clean_seen(plan if isinstance(plan, dict) else {}), dt


def gpu_alone():
    import subprocess
    q = subprocess.run(['nvidia-smi', '--query-compute-apps=pid,process_name', '--format=csv,noheader'], capture_output=True, text=True).stdout
    others = [l for l in q.splitlines() if l.strip() and 'ollama' not in l]
    return not others, q


def run():
    pre = json.loads((OUT / 'prereg.json').read_text())
    assert not (OUT / 'raw.jsonl').exists(), 'run은 1회만'
    ok, q = gpu_alone()
    if not ok:
        print('멈춤: GPU를 쓰는 다른 계산이 있음\n' + q); sys.exit(3)
    for it in pre['items'] + pre['neg']:
        assert sha(it['path']) == it['sha256'], f'장 바뀜: {it["path"]}'
    with open(OUT / 'raw.jsonl', 'x') as f:
        f.write(json.dumps(dict(gpu=q), ensure_ascii=False) + '\n')
        ask(pre['items'][0]['path'])   # 모델 올리기(기록 안 함, 지연 통계에서 뺌)
        for kind_, lst in (('item', pre['items']), ('neg', pre['neg'])):
            for it in lst:
                raw, seen, dt = ask(it['path'])
                f.write(json.dumps(dict(set=kind_, path=it['path'], raw=raw, seen=seen, dt=round(dt, 3)), ensure_ascii=False) + '\n')
                f.flush()
    print('run 끝')


def yolo():
    pre = json.loads((OUT / 'prereg.json').read_text())
    assert not (OUT / 'yolo.jsonl').exists()
    paths = [it['path'] for it in pre['items']] + [it['path'] for it in pre['neg']]
    with open(OUT / 'yolo.jsonl', 'x') as f:
        for p, d in zip(paths, yolo_dets(paths)):
            f.write(json.dumps(dict(path=p, dets=d), ensure_ascii=False) + '\n')


def report():
    pre = json.loads((OUT / 'prereg.json').read_text())
    R = [json.loads(l) for l in (OUT / 'raw.jsonl').read_text().splitlines()][1:]
    Y = {json.loads(l)['path']: json.loads(l)['dets'] for l in (OUT / 'yolo.jsonl').read_text().splitlines()} if (OUT / 'yolo.jsonl').exists() else {}
    truth = {it['path']: it for it in pre['items']}
    cell = collections.defaultdict(lambda: dict(n=0, kind=0, ori=0))
    yk = collections.Counter()
    for r in R:
        if r['set'] != 'item':
            continue
        t = truth[r['path']]
        c = cell[t['cell']]
        c['n'] += 1
        same = [s for s in r['seen'] if s['kind'] == t['kind']]
        if same:
            c['kind'] += 1
            if len(same) == 1 and same[0]['orientation'] == t['ori']:
                c['ori'] += 1
        yk['n'] += 1
        yk['hit'] += any(d[0] == t['item'] for d in Y.get(r['path'], []))
    n = sum(c['n'] for c in cell.values())
    ori_all = sum(c['ori'] for c in cell.values()) / n
    cells = {k: dict(v, ori_acc=round(v['ori'] / v['n'], 3), kind_acc=round(v['kind'] / v['n'], 3)) for k, v in sorted(cell.items())}
    neg = [r for r in R if r['set'] == 'neg']
    fs = sum(1 for r in neg if r['seen']) / len(neg)
    yfs = sum(1 for r in neg if Y.get(r['path'])) / len(neg) if Y else None
    dts = sorted(r['dt'] for r in R)
    pct = lambda q: round(dts[min(len(dts) - 1, int(q * len(dts)))], 2)  # noqa: E731
    passed = ori_all >= THR_ALL and all(v['ori_acc'] >= THR_CELL for v in cells.values())
    res = dict(n_items=n, kind_acc=round(sum(c['kind'] for c in cell.values()) / n, 3), ori_acc=round(ori_all, 3), cells=cells,
               neg_n=len(neg), false_seen=round(fs, 3), latency_p50=pct(.5), latency_p90=pct(.9),
               yolo=dict(item_hit=round(yk['hit'] / yk['n'], 3) if Y else None, neg_false=yfs, note=pre['yolo_note']),
               threshold=pre['threshold'], ori_from_photo=passed,
               prereg_sha=sha(OUT / 'prereg.json'), raw_sha=sha(OUT / 'raw.jsonl'))
    (OUT / 'results.json').write_text(json.dumps(res, ensure_ascii=False, indent=1))
    (OUT / 'gate.json').write_text(json.dumps(dict(ori_from_photo=passed, results_sha=sha(OUT / 'results.json'),
                                                   note='VLA-SKILL-V1 평가 문턱(Claude 제안값) 결과, 원주 사진 기준'), ensure_ascii=False))
    print(json.dumps(res, ensure_ascii=False, indent=1))


if __name__ == '__main__':
    cmd = sys.argv[1]
    if cmd == 'select':
        select()
    elif cmd == 'freeze':
        freeze(sys.argv[2])
    elif cmd == 'run':
        run()
    elif cmd == 'yolo':
        yolo()
    elif cmd == 'report':
        report()
