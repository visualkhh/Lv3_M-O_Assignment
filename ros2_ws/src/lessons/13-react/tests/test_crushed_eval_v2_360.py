#!/usr/bin/env python3
"""crushed_eval_v2_360 시험(Lv3 CRUSHED-360-01 S1~S6) — 가짜 자료 + 실제 입력 읽기만. GPU·쓰기 없음(임시 폴더만). python3로 실행.
1) 판정 규칙·crop 규칙이 v1(809b5064)·C4 360 코드와 같은 함수/같은 결과
2) 합성 360 변환(메모리) == orbit_convert_360.conv_rgb, 합성 행 = v1과 같은 8,726행·상자 = OC.box
3) prereg 사전 고정 경계: 코드·의존 파일 변경 거부, 변환·특징·찌그러짐 모델 출력이 있으면 새 prereg 거부
4) E3 분할(5a374255) 라벨이 분할 파일의 품목별 장 수와 같음, 변환이 각도·i를 바꾸지 않음
5) 보고 항목(알파 격자 끝·LOFO 클래스별 하락·can .05) 계산, E3 검증 부분 정확도, Lv3 K1 crop 바닥·띠 나눔과 E2 재계산 일치
6) 실물 360 특징 키 = 360 색인, GPU 동시 작업 판별, 디스크 하한
"""
import hashlib, json, shutil, sys, tempfile
from pathlib import Path

import numpy as np
from PIL import Image

HERE = Path(__file__).resolve()
sys.path.insert(0, str(HERE.parents[1]))
import crushed_eval_v2_360 as V        # noqa: E402

E, RV, OC, CC, SP, BH = V.E, V.RV, V.OC, V.CC, V.SP, V.BH
FAILS = []


def check(name, cond, info=''):
    print(('PASS ' if cond else 'FAIL ') + name, info if not cond else '')
    if not cond:
        FAILS.append(name)


def raises(fn, exc=(AssertionError, SystemExit)):
    try:
        fn()
    except exc:
        return True
    return False


sha = lambda p: hashlib.sha256(Path(p).read_bytes()).hexdigest()
T = Path(tempfile.mkdtemp(prefix='p3-ce360-'))
rng = np.random.default_rng(0)

# 1) 같은 규칙
check('판정 함수는 v1 것 그대로(import)', all(getattr(V.E, f) is getattr(E, f) for f in ('c4', 'decide', 'e2_core', 'box_table'))
      and V.E.__file__ == E.__file__ and sha(E.__file__).startswith('809b5064'))
check('기준값 v1과 같음(.95/.05/.02/.03, rev box_only)', (E.CEIL, E.GAIN1, E.DROP2, E.GAIN3, E.PRIMARY) == (.95, .05, .02, .03, ('rev', 'box_only')))
check('알파 격자·품목·회색이 480 모듈과 360 모듈에서 같음', E.RV.ALPHAS == RV.ALPHAS and E.RV.ITEMS == RV.ITEMS and E.RV.GREY == RV.GREY)
boxes = ([200, 150, 60, 120], [0, 0, 30, 30], [600, 300, 50, 70], [-5, 200, 40, 40], [85, 10, 200, 90], [300, 330, 20, 40])
check('정사각 crop 규칙: v1·360·변환 도구 같은 값', all(E.RV.square(b) == RV.square(b) == CC.square(b) for b in boxes))
im360 = Image.fromarray(rng.integers(0, 255, (360, 640, 3), np.uint8))
gm = np.zeros((360, 640), bool)
ok = True
for b in boxes:
    a, c = E.crop2(im360, b), RV.crops(im360, b, gm)
    ok &= all(np.array_equal(np.asarray(a[v]), np.asarray(c[v])) for v in E.VARS)
check('crop2(640×360) == C4 360 crops의 main·box_only', ok)

# 2) 합성 변환
src = T / 'syn.jpg'
Image.fromarray(rng.integers(0, 255, (480, 640, 3), np.uint8)).save(src, quality=90)
OC.conv_rgb(src, T / 'syn360.png')
a, b = np.asarray(V.syn360(Image.open(src))), np.asarray(Image.open(T / 'syn360.png'))
check('syn360(메모리) == orbit_convert_360.conv_rgb 화소 동일', a.shape == (360, 640, 3) and np.array_equal(a, b))
check('회색 띠 값 114, 띠 폭 80', (a[:, :80] == 114).all() and (a[:, 560:] == 114).all())
S = V.synth_rows_360()
v1rows = [json.loads(x) for x in (E.OUT / 'synth_rows.jsonl').read_text().splitlines()]
check('합성 행 = v1 8,726행 같은 순서', len(S) == len(v1rows) == 8726 and [(r['id'], r['k']) for r in S] == [(r['id'], r['k']) for r in v1rows])
check('합성 상자 = OC.box(v1 상자), 폭·높이 > 0', all(r['box'] == OC.box(q['box']) and r['box480'] == q['box'] for r, q in zip(S, v1rows))
      and all(r['box'][2] > 0 and r['box'][3] > 0 for r in S))
bc = V.band_counts(S)
print('  합성 crop 회색 띠 닿음:', bc)
check('band_counts == CC.band_hit 수', bc['band_hits'] == sum(CC.band_hit(r['box']) for r in S) and bc['n'] == 8726)

# 3) prereg 경계 (임시 폴더; 실제 입력은 읽기만)
saved = (V.OUT, V.V1_DIR, CC.OUT_IMG, CC.OUT_IDX)
V.OUT, V.V1_DIR = T / 'out', T / 'v1'
CC.OUT_IMG, CC.OUT_IDX = T / 'img360', T / 'idx360'
V.V1_DIR.mkdir()
for k in V.V1_RECORD:
    (V.V1_DIR / k).write_bytes(k.encode())
try:
    check('prereg 없으면 거부', raises(lambda: V.check_prereg()))
    V.prereg()
    pr, path = V.latest_prereg()
    check('첫 파일 이름 prereg_v2.json', path.name == 'prereg_v2.json' and pr['version'] == 2)
    check('prereg에 코드·의존 6개·입력 6개 SHA', pr['code_sha256'] == sha(V.__file__) and len(pr['deps_sha256']) == 6
          and len(pr['inputs_sha256']) == 6 and pr['inputs_sha256']['e3_split'].startswith('5a374255'))
    check('prereg 기록: 찌그러진 바퀴 있음·모델 출력 0·변환 전', pr['crushed_laps_present_at_prereg'] != []
          and pr['crushed_model_outputs_at_prereg'] == [] and pr['converted_at_prereg'] is False)
    check('check_prereg 통과', V.check_prereg()['version'] == 2)
    code = T / 'code.py'; code.write_text('x = 1\n')
    check('코드 바뀌면 거부', raises(lambda: V.check_prereg(code=code)))
    dp = dict(V.deps()); dp['crushed_e3_split_v1'] = code
    check('의존 파일 바뀌면 거부', raises(lambda: V.check_prereg(dep_paths=dp)))
    CC.OUT_IMG.mkdir()
    check('변환 출력 있으면 새 prereg 거부', raises(V.prereg))
    CC.OUT_IMG.rmdir()
    (V.V1_DIR / 'crushed_features.npz').write_bytes(b'x')
    check('v1 찌그러짐 특징 있으면 새 prereg 거부', raises(V.prereg))
    (V.V1_DIR / 'crushed_features.npz').unlink()
    (V.OUT / 'synth_features.npz').write_bytes(b'x')
    check('합성 특징 있으면 새 prereg 거부', raises(V.prereg))
    (V.OUT / 'synth_features.npz').unlink()
    V.prereg()
    check('출력 없으면 새 버전 v3 가능(변환 전만)', V.latest_prereg()[1].name == 'prereg_v3.json')
    check('freeze 전 extract_crushed 거부', raises(V.extract_crushed))
finally:
    V.OUT, V.V1_DIR, CC.OUT_IMG, CC.OUT_IDX = saved

# 4) E3 분할
R480 = [r for r in (json.loads(x) for x in CC.INDEX.read_text().splitlines()) if r['split'] == 'crushed_eval' and r['review'] == 'ok']
lab = V.e3_labels(R480)
sp = json.loads(V.SPLIT.read_text())
cnt = {}
for r, l in zip(R480, lab):
    cnt.setdefault(r['lap'], {'train': 0, 'val': 0, 'gap': 0})[l] += 1
check('E3 라벨 장 수 = 분할 파일 picked_3deg(회차별)',
      all(cnt[k] == {x: v['counts']['picked_3deg'][x] for x in ('train', 'val', 'gap')} for k, v in sp['laps'].items()), cnt)
print('  품목별:', V.e3_counts(R480, lab))
q = [CC.conv_row(r) for r in R480[:50]]
check('변환이 lap·i·run·angle_deg를 바꾸지 않음', all(all(a[k] == b[k] for k in ('lap', 'i', 'run', 'angle_deg')) for a, b in zip(q, R480)))
check('변환 상자 = OC.box', all(a['box_rev'] == OC.box(b['box_rev']) for a, b in zip(q, R480)))

# 5) 보고 항목
c4 = lambda d: dict(per_class={k: dict(laps=2, acc=v) for k, v in d.items()})
e2 = {'rev': dict(crushed={'a': dict(alpha=.1), 'b': dict(alpha=100.), 'bprime': dict(alpha=10000.), 'c': dict(alpha=10.)},
                  lofo={'a': c4({'can': .9, 'pet': .8, 'pack': .7}), 'b': c4({'can': .8, 'pet': .81, 'pack': .7})})}
f = V.report_flags(e2)['rev']
check('알파 격자 끝 표시(a .1, bprime 1e4)', f['alpha_at_grid_edge'] == ['a', 'bprime'])
check('LOFO 클래스별 하락·can .05 초과 표시', f['lofo_drop_per_class'] == {'can': .1, 'pet': -.01, 'pack': 0.} and f['can_drop_over_05'])
s = V.subset_acc([0, 1, 1, 2], [0, 1, 0, 2], ['A', 'A', 'B', 'B'], [True, True, True, False])
check('E3 검증 부분 정확도(회차별)', s['n'] == 3 and s['acc'] == .667 and s['per_lap'] == {'A': dict(n=2, acc=1.), 'B': dict(n=1, acc=0.)})

# 5b) Lv3 K1: crop 바닥 160·회색 띠별 나눔(기술 통계만)
rows = [dict(box_rev=[300, 100, 40, 60], box_auto=[300, 100, 100, 100]),      # 바닥 160(108→160), 띠 아님 / 180, 띠 아님
        dict(box_rev=[85, 100, 40, 60], box_auto=[85, 100, 40, 60]),          # 바닥, 띠 닿음(x0 25)
        dict(box_rev=[250, 50, 120, 150], box_auto=[250, 50, 120, 150])]      # 270, 띠 아님
fl, bd = V.crop_flags(rows, 'rev')
check('crop_flags(rev): 바닥 [T,T,F], 띠 [F,T,F]', fl.tolist() == [True, True, False] and bd.tolist() == [False, True, False])
fl2, _ = V.crop_flags(rows, 'auto')
check('crop_flags는 조건별 상자를 씀(auto 첫 행 바닥 아님)', fl2.tolist() == [False, True, False])
k = V.k1_split([0, 1, 2], [0, 0, 2], ['A', 'A', 'B'], fl, bd)
check('k1_split: 바닥 yes 2장 .5 / no 1장 1.0, 띠 yes 1장 0',
      k['floor160']['yes']['n'] == 2 and k['floor160']['yes']['acc'] == .5 and k['floor160']['no']['acc'] == 1.
      and k['band']['yes'] == dict(n=1, acc=0., per_lap={'A': dict(n=1, acc=0.)}) and k['cells']['floor_no_band_yes']['n'] == 0)
# e2_preds가 e2_core와 같은 알파·C4를 재현(가짜 세계)
rr = np.random.default_rng(3)
M = np.zeros((3, 12)); M[np.arange(3), np.arange(3)] = 3; M[np.arange(3), np.arange(3) + 6] = 3
yr = np.repeat(np.arange(3), 40); lapr = np.array([f'R{k}_{j}' for k in range(3) for j in range(2) for _ in range(20)])
Xr = M[yr] + rr.normal(size=(120, 12))
yc = np.repeat(np.arange(3), 20); lapc = np.array([f'C{k}_{j}' for k in range(3) for j in range(2) for _ in range(10)])
Xc = M[yc] + 2 * rr.normal(size=(60, 12))
Sf = [dict(cls=c, state=st, lying=bool(rr.random() < .3)) for c in E.TYPES for st, n in (('crushed', 20), ('intact', 60)) for _ in range(n)]
ys = np.array([E.TYPES.index(r['cls']) for r in Sf]); gs = np.array([f'S{i % 3}' for i in range(len(Sf))])
cr = np.array([r['state'] == 'crushed' for r in Sf]); Xs = M[ys] + rr.normal(size=(len(Sf), 12))
bpi = E.bprime_sample(Sf)
core = E.e2_core(Xr, yr, lapr, {'main': Xc}, yc, lapc, Xs, ys, gs, cr, bpi)
ep = V.e2_preds(Xr, yr, lapr, {'main': Xc}, Xs, ys, gs, cr, bpi)
cls_c = np.array([E.TYPES[k] for k in yc])
check('e2_preds 알파 = e2_core 알파(a·b·bprime·c)', all(ep[n]['alpha'] == core['crushed'][n]['alpha'] for n in ep))
check('e2_preds C4 = e2_core C4', all(abs(E.c4(lapc, cls_c, ep[n]['pred']['main'] == yc)['score'] - core['crushed'][n]['main']['score']) < 1e-12 for n in ep))

# 6) 입력·자원
Rr, Z = V._real()
check('실물 360 특징 3479행 키 = 360 색인', len(Rr) == 3479 and Z['rev_main'].shape == (3479, 960))
check('GPU 판별: ollama·python·isaac 정지, rustdesk 통과',
      all(V.GPU_BAD.search(x) for x in ('1, ollama, 900 MiB', '2, /usr/bin/python3, 1 MiB', '3, kit/isaac, 5 MiB'))
      and not V.GPU_BAD.search('278319, /usr/share/rustdesk/rustdesk, 140 MiB'))
check('상자 머리 보조 이동 증강 꺼짐(주 조건)', BH.AUG_SHIFT is False)
check('디스크 하한: 쓰고 나서 10 GiB 미만이면 정지', raises(lambda: V.disk_check(10 ** 6), SystemExit))
check('실제 출력은 prereg 말고 없음(이 시험이 안 만듦)', V.outputs_after_prereg() == [] and V.crushed_model_outputs() == [])

shutil.rmtree(T)
print('결과:', 'ALL PASS' if not FAILS else f'{len(FAILS)} FAIL {FAILS}')
sys.exit(1 if FAILS else 0)
