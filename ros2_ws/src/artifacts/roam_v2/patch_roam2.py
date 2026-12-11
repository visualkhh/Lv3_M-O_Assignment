#!/usr/bin/env python3
"""ROAM-SEARCH-02 패치: search_spin 17a65a71(ROAM-SEARCH-01 (a)) → 다가가며 확인·모든 종류 기억·물품 없음 칸·다음 보기 자리.
사용: python3 patch_roam2.py <입력 search_spin.py> <출력>. Lv3 12-11 조건부 승인(요청서 ROAM_B_REQUEST_20261211.md Q1~Q6).
모두 --mem일 때만(미션이 줌). --mem 없으면 search_spin 17a65a71과 같은 동작(새 이름을 안 거침)."""
import hashlib
import sys

src, dst = sys.argv[1], sys.argv[2]
s = open(src, encoding='utf-8').read()
BASE = sys.argv[3] if len(sys.argv) > 3 else '17a65a71'
assert hashlib.sha256(s.encode()).hexdigest().startswith(BASE), f'입력은 search_spin {BASE}여야 함'


def rep(a, b, n=1):
    global s
    assert s.count(a) == n, (s.count(a), a[:90])
    s = s.replace(a, b)


# 1) 인자
rep("                         '안 주면 지금과 같음')\n",
    "                         '안 주면 지금과 같음')\n"
    "    ap.add_argument('--mem-kinds', default='',\n"
    "                    help='ROAM-SEARCH-02(12-11): 미션 물품 목록 \"이름:자세,…\"(mission_run이 줌). 기억은 이 물품들 꼭대기 범위 합집합으로 넣고 '\n"
    "                         '쓸 때 이 실행 물품으로 거름. 물품 없음 칸은 가장 큰 물품이 화면 안일 때만. 비면 이 실행 물품 하나(--mem일 때만)')\n"
    "    ap.add_argument('--roam-views', type=int, default=RM.N_VIEW,\n"
    "                    help=f'ROAM-SEARCH-02: 물품 찾기 바퀴 뒤 힌트가 없을 때 아직 안 본 칸이 많은 본 바닥 자리로 옮겨 다시 도는 횟수 상한'\n"
    "                         f'(기본 {RM.N_VIEW} — Claude 제안값, --mem일 때만)')\n")

# 2) 상태
rep("    ROAM_FAR = (1e9, 1e9)   # 빈손 이동 막힘 재계획에서 수거함 둘레 점을 빼지 않음(BIN-RESET-01 FAR와 같은 뜻)\n",
    "    ROAM_FAR = (1e9, 1e9)   # 빈손 이동 막힘 재계획에서 수거함 둘레 점을 빼지 않음(BIN-RESET-01 FAR와 같은 뜻)\n"
    "    ROAM2 = dict(views=0, explore=[], not_target=[], undecided=[], chk_calls=0, chk_ms=0.0)   # ROAM-SEARCH-02 기록(RUNLOG roam.v2)\n"
    "    ROAM['v2'] = ROAM2\n"
    "    CHK_T = [0.0, None]   # ROAM-02 물품 없음 칸 표시 마지막 시각·자세(Pi CPU: .5 s·5 cm·8° 넘을 때만)\n"
    "    RUN_CRIT = [None]     # ROAM-02 기억 덩어리가 이 실행 물품 기준에 맞나(hints crit)\n"
    "    CHK_CYL = [None]      # ROAM-02 물품 없음 칸 화면 안 판정 원기둥(가장 큰 미션 물품 (반지름, 높이))\n"
    "    RUN_CYL = [None]      # ROAM-02 '대상 아님' 화면 안 판정 원기둥(이 실행 물품)\n"
    "    UNION_TOP = [None]    # ROAM-02 미션 물품 꼭대기 합집합\n"
    "    ROAM_RGB = [None]     # ROAM-02 기억 덩어리 빨강 비율용 마지막 컬러\n"
    "    VIEW_RING = [None]    # ROAM-02 보기 자리 점수용 고리(정면 자세 FK + 공장 K)\n"
    "    item_cyl = lambda k, o: (None if ITEM_TOP.get(k, {}).get(o) is None else   # noqa: E731  (반지름, 높이): 누우면 길이 절반을 반지름으로\n"
    "                             ((ITEM_TOP[k]['standing'] / 2 if o == 'lying' else ITEM_HALF_W.get(k, 0.031)), ITEM_TOP[k][o]))\n")

# 3) LO 보정: 확인 칸도 같은 G(경기장은 Mem.drift가 apply_pt로)
rep("            MEM[0].drift(lambda p: NS.apply_pt(G, p))\n",
    "            MEM[0].drift(lambda p: NS.apply_pt(G, p))\n"
    "            if MEM[0].chk is not None:   # ROAM-SEARCH-02: 물품 없음 칸도 같은 G\n"
    "                MEM[0].chk.drift(G)\n")

# 4) frame_result: 물품 없음 칸 표시
rep("        dep = img_array(d)\n        seen_add(dep, T)\n",
    "        dep = img_array(d)\n        seen_add(dep, T)\n"
    "        if getattr(a, 'mem', None) and MEM[0] is not None:   # ROAM-SEARCH-02: 물품 없음 칸·기억 덩어리 빨강 비율용 컬러\n"
    "            ROAM_RGB[0] = c\n"
    "            roam_mark(dep, T)\n")

# 5) roam_bin_items: 미션 물품 합집합으로, 색은 빼지 않고 기록
rep("""            lim = item_top_lim(a.item, a.orientation, a.top_tol, a.standing_top_min)
            if lim is not None:
                OAR.TOP_MIN, OAR.TOP_MAX = lim
            OAR.R_MAX = RM.HINT_MAX
            fi = drop_near_bins(find_roi_split(cut_range_edges(dep, S['info'].k, T) if ITEM_CUT else dep, S['info'].k, T, base), tags)
            if a.item in ITEM_COLOR:
                col = img_array(c) if c is not None and getattr(c, 'encoding', '') in ('rgb8', 'bgr8') else None
                fi = drop_wrong_color(fi, col, a.item)
            return [dict(xy=cc['xy'], dist=cc['dist'], width=cc['width'], top=cc['top'])
                    for cc in RM.item_like(fi, BIN_LIM['R_MIN'], RM.HINT_MAX, S['info'].width, S['info'].height, OAR.TOP_MAX,
                                           (OAR.WIDTH_MIN, OAR.WIDTH_MAX))]
""", """            lim = UNION_TOP[0] or item_top_lim(a.item, a.orientation, a.top_tol, a.standing_top_min)   # ROAM-SEARCH-02: 미션 물품 꼭대기 합집합
            if lim is not None:
                OAR.TOP_MIN, OAR.TOP_MAX = lim
            OAR.R_MAX = RM.HINT_MAX
            fi = drop_near_bins(find_roi_split(cut_range_edges(dep, S['info'].k, T) if ITEM_CUT else dep, S['info'].k, T, base), tags)
            col = img_array(c) if c is not None and getattr(c, 'encoding', '') in ('rgb8', 'bgr8') else None
            if a.item in ITEM_COLOR and UNION_TOP[0] is None:
                fi = drop_wrong_color(fi, col, a.item)
            out = []
            for cc in RM.item_like(fi, BIN_LIM['R_MIN'], RM.HINT_MAX, S['info'].width, S['info'].height, OAR.TOP_MAX,
                                   (OAR.WIDTH_MIN, OAR.WIDTH_MAX)):
                red = cc.get('red')   # ROAM-02: 빼지 않고 빨강 비율을 기록(쓸 때 콜라 실행만 RUN_CRIT가 거름)
                if red is None and col is not None and cv2 is not None and cc.get('roi') is not None:
                    red = round(float(red_frac(col, cc['roi'])), 3)
                out.append(dict(xy=cc['xy'], dist=cc['dist'], width=cc['width'], top=cc['top'], red=red,
                                cut=not any(cc is q for q in fi.get('candidates') or [])))
            return out
""")

# 6) roam_collect: 수거함 찾기 장은 빨강·잘림도, 물품 찾기 장은 미션 물품 합집합(다른 종류는 1.40 안도)
rep("""            for cc in f.get('item_like') or []:
                m.add_blob(cc['xy'], cc['dist'], cc['width'], cc['top'], 'bin_look', t)
        else:
            for cc in RM.item_like(f, ITEM_R_FAR, RM.HINT_MAX, S['info'].width, S['info'].height, OAR.TOP_MAX,
                                   (OAR.WIDTH_MIN, OAR.WIDTH_MAX)):
                if cc['dist'] > ITEM_R_FAR:
                    m.add_blob(cc['xy'], cc['dist'], cc['width'], cc['top'], 'item_far', t)
""", """            for cc in f.get('item_like') or []:
                m.add_blob(cc['xy'], cc['dist'], cc['width'], cc['top'], 'bin_look', t, red=cc.get('red'), cut=cc.get('cut', False))
        elif UNION_TOP[0] is not None:   # ROAM-SEARCH-02 Q3: 미션 물품 꼭대기 합집합 — 이 실행 물품 후보는 1.40 밖만(안은 회전 찾기가 바로 확인)
            col = [None, False]
            for cc in RM.item_like_union(f, OAR.R_MIN, RM.HINT_MAX, S['info'].width, S['info'].height, UNION_TOP[0][0], UNION_TOP[0][1],
                                         (OAR.WIDTH_MIN, OAR.WIDTH_MAX)):
                if cc['cand'] and cc['dist'] <= ITEM_R_FAR:
                    continue
                red = cc['red']
                if red is None and cc.get('roi') is not None and cv2 is not None:
                    if not col[1]:
                        cm = ROAM_RGB[0]
                        col[0] = img_array(cm) if cm is not None and getattr(cm, 'encoding', '') in ('rgb8', 'bgr8') else None
                        col[1] = True
                    if col[0] is not None:
                        red = round(float(red_frac(col[0], cc['roi'])), 3)
                m.add_blob(cc['xy'], cc['dist'], cc['width'], cc['top'], 'item_far' if cc['dist'] > ITEM_R_FAR else 'item_near', t,
                           red=red, cut=cc['cut'])
        else:
            for cc in RM.item_like(f, ITEM_R_FAR, RM.HINT_MAX, S['info'].width, S['info'].height, OAR.TOP_MAX,
                                   (OAR.WIDTH_MIN, OAR.WIDTH_MAX)):
                if cc['dist'] > ITEM_R_FAR:
                    m.add_blob(cc['xy'], cc['dist'], cc['width'], cc['top'], 'item_far', t)
""")

# 7) roam_visit 교체 + 새 함수들
i0 = s.index('    def roam_visit(kind, dismissed, avoid, far_only=False):\n')
i1 = s.index('    def gather(kind, n=10, timeout=8.0, done=None):\n')
NEW = open(__file__.replace('patch_roam2.py', 'roam2_funcs.py.txt'), encoding='utf-8').read()
s = s[:i0] + NEW + s[i1:]

# 8) search_cont: 다음 보기 자리 바퀴
rep("        dismissed = []\n        for rnd in range(a.rounds):\n",
    "        dismissed = []\n"
    "        n_rounds = a.rounds + (int(getattr(a, 'roam_views', 0) or 0) if getattr(a, 'mem', None) and kind == 'item' else 0)   # ROAM-SEARCH-02: 다음 보기 자리 바퀴\n"
    "        for rnd in range(n_rounds):\n")
rep("            if rnd + 1 < a.rounds and not moved:   # 힌트 보러 움직였으면 그 자리에서 다음 바퀴(앞으로 더 안 감)\n",
    "            if getattr(a, 'mem', None) and kind == 'item' and not moved and rnd + 1 < n_rounds:   # ROAM-SEARCH-02: 안 본 칸이 많은 본 바닥 자리로\n"
    "                moved = roam_explore(kind, dismissed, avoid)\n"
    "                if not moved and rnd + 1 >= a.rounds:   # 더 갈 자리 없고 기본 바퀴도 다 돎\n"
    "                    break\n"
    "            if rnd + 1 < a.rounds and not moved:   # 힌트 보러 움직였으면 그 자리에서 다음 바퀴(앞으로 더 안 감)\n")

# 9) 기억 읽은 뒤 ROAM-02 준비
rep("            print(f'[기억] {why_m}', flush=True)\n",
    "            kinds_m = RM.parse_kinds(a.mem_kinds, a.item, a.orientation)   # ROAM-SEARCH-02\n"
    "            UNION_TOP[0] = RM.union_top(kinds_m, lambda k, o: item_top_lim(k, o, a.top_tol, a.standing_top_min))\n"
    "            CHK_CYL[0] = RM.biggest_cyl(kinds_m, item_cyl)\n"
    "            RUN_CYL[0] = item_cyl(a.item, a.orientation) if a.item else None\n"
    "            lim_m = item_top_lim(a.item, a.orientation, a.top_tol, a.standing_top_min) if a.item else None\n"
    "            RUN_CRIT[0] = None if lim_m is None else (lambda it, lim=lim_m, red=ITEM_COLOR.get(a.item, {}).get('min_red'): RM.blob_fits(it, lim, red))\n"
    "            if MEM[0].chk is None:\n"
    "                MEM[0].chk = RM.Checked()\n"
    "            if MEM[0].arena is None:\n"
    "                MEM[0].arena = RM.Arena.from_start()\n"
    "            ROAM2.update(kinds=[f'{k}:{o}' for k, o in kinds_m], union_top=UNION_TOP[0], chk_cyl=CHK_CYL[0], run_cyl=RUN_CYL[0],\n"
    "                         arena=MEM[0].arena.note, roam_views=a.roam_views, d_not=RM.D_NOT, step=RM.STEP)\n"
    "            print(f'[기억] {why_m}', flush=True)\n"
    "            print(f'[기억] 물품 {ROAM2[\"kinds\"]} 꼭대기 합집합 {UNION_TOP[0]}, 보기 자리 상한 {a.roam_views}, 대상 아님 거리 {RM.D_NOT} m', flush=True)\n")

open(dst, 'w', encoding='utf-8').write(s)
print(dst, hashlib.sha256(s.encode()).hexdigest()[:8])
