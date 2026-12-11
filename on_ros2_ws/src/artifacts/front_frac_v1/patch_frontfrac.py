"""FRONT-FRAC-01(12-11, 사용자 "뒤쪽 라이다가 문제고 어차피 수거함은 정면에 있을건데 정면 라이다만 일치율 반영시키면되지않나?",
"계산결과 괜찮으면 바로 수정하고 올려"): 정렬점 재고정(bin_reloc)에서
  - 정합(ICP)은 지금처럼 전체 scan으로 한다(정면 점만 정합하면 105913 재생에서 31 cm 다른 곳으로 수렴 → 안 씀).
  - 품질 판정의 짝 비율만 정면 ±RELOC_FRONT_DEG 점으로 센다(112820: 로봇 왼쪽 뒤 사람 30점 → 전체 .822, 정면 ±90° .976).
  - Lv3 조건(수거함이 옮겨진 경우를 성공으로 받지 않기): 보정한 자세로 본 지금 scan에서 기억한 수거함 상자(외곽+.03) 안에
    기준과 짝(.10 m 안)인 점이 BIN_REF_MIN(8)개 이상이어야 한다.
  - 보정 크기 한계(.20 m·10°)는 그대로.
사용: python3 patch_frontfrac.py <기준 search_spin.py(b34d9c00)> <출력>"""
import hashlib, sys
src = open(sys.argv[1], encoding='utf-8').read()
assert hashlib.sha256(src.encode()).hexdigest().startswith('b34d9c00'), '기준판이 b34d9c00이 아님'

def rep(a, b):
    global src
    assert src.count(a) == 1, a[:60]
    src = src.replace(a, b)

rep("RELOC_MAX_TH = math.radians(10)   # 이보다 많이 돌리면 넣지 않음(13)\n",
    "RELOC_MAX_TH = math.radians(10)   # 이보다 많이 돌리면 넣지 않음(13)\n"
    "RELOC_FRONT_DEG = 90.0       # 12-11 FRONT-FRAC-01: 정렬점 재고정 짝 비율은 정면 ±이 각 안 점으로만 센다(뒤쪽 사람·선 때문에 거부되지 않게)\n"
    "\n\n"
    "def reloc_front_check(A, B, T, ref_P, center, n, front_deg=RELOC_FRONT_DEG, pair_d=0.10,\n"
    "                      half_depth=0.098, half_w=0.13, pad=0.03):\n"
    "    \"\"\"FRONT-FRAC-01: 전체 scan 정합 T(B→A)로 옮긴 지금 점의 짝(기준 점 pair_d 안) 비율을 정면 ±front_deg 점으로만 세고,\n"
    "    기억한 수거함 상자(외곽+pad, NS.bin_box_count와 같은 상자) 안 지금 점 수와 그중 짝인 점 수를 센다.\n"
    "    pair_d는 부르는 쪽이 NS.ICP_PAIR_D(.10)를 넘김(기본값에 NS를 쓰지 않음: 시험이 모듈 문장만 따로 실행).\n"
    "    A·B: base 점(기준·지금), ref_P: 기준 자리 odom SE2(수거함 center·n과 같은 좌표). → dict.\"\"\"\n"
    "    A = np.asarray(A, float)\n"
    "    B = np.asarray(B, float)\n"
    "    T = np.asarray(T, float)\n"
    "    ref_P = np.asarray(ref_P, float)\n"
    "    Bt = B @ T[:2, :2].T + T[:2, 2]\n"
    "    d = np.sqrt(((Bt[:, None, :] - A[None, :, :]) ** 2).sum(-1).min(1)) if len(A) and len(B) else np.full(len(B), np.inf)\n"
    "    ok = d < pair_d\n"
    "    front = np.abs(np.degrees(np.arctan2(B[:, 1], B[:, 0]))) <= front_deg\n"
    "    nf = int(front.sum())\n"
    "    P = Bt @ ref_P[:2, :2].T + ref_P[:2, 2]\n"
    "    nv = np.asarray(n, float) / (np.linalg.norm(n) or 1.0)\n"
    "    v = P - np.asarray(center, float)\n"
    "    inb = (np.abs(v @ nv) <= half_depth + pad) & (np.abs(v @ np.array([-nv[1], nv[0]])) <= half_w + pad)\n"
    "    return dict(frac_front=float(ok[front].mean()) if nf else 0.0, n_front=nf, n_all=int(len(B)),\n"
    "                frac_all=float(ok.mean()) if len(B) else 0.0, n_bin_now=int(inb.sum()), n_bin_ok=int((inb & ok).sum()))\n")

rep("            ok, why = NS.icp_ok(T, rms, frac, D, check_odom=False)   # 보정 크기는 아래 Q4 한계로\n",
    "            fc = reloc_front_check(ref['pts'], pts, T, ref['P'], BREF[0]['center'], BREF[0]['n'], pair_d=NS.ICP_PAIR_D)   # FRONT-FRAC-01\n"
    "            ok, why = NS.icp_ok(T, rms, fc['frac_front'], D, check_odom=False)   # 보정 크기는 아래 Q4 한계로. 짝 비율은 정면 점만\n"
    "            why = f'{why}(정면 ±{RELOC_FRONT_DEG:.0f}° {fc[\"n_front\"]}점, 전체 짝 {frac:.2f})'\n"
    "            if ok and fc['n_bin_ok'] < BIN_REF_MIN:   # Lv3: 수거함이 옮겨진 경우를 성공으로 받지 않게\n"
    "                ok, why = False, f'기억한 수거함 자리에 짝인 점 {fc[\"n_bin_ok\"]}개 < {BIN_REF_MIN}(상자 안 {fc[\"n_bin_now\"]}개) → 수거함이 옮겨졌을 수 있음'\n")

rep("            RUNLOG.append(dict(bin_reloc=dict(ok=ok, why=why, rms=round(rms, 4), frac=round(frac, 2), shift=round(sh, 3),\n",
    "            RUNLOG.append(dict(bin_reloc=dict(ok=ok, why=why, rms=round(rms, 4), frac=round(frac, 2), frac_front=round(fc['frac_front'], 3),\n"
    "                                              n_front=fc['n_front'], n_bin_now=fc['n_bin_now'], n_bin_ok=fc['n_bin_ok'], shift=round(sh, 3),\n")

open(sys.argv[2], 'w', encoding='utf-8').write(src)
print('후보', hashlib.sha256(src.encode()).hexdigest()[:8])
