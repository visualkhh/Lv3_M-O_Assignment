#!/usr/bin/env python3
"""CRUSHED-CAND-02: 세운 채 찌그러진 물품을 기본으로 찾기(사용자 12-11 "세운 채 찌그러진 물품은 넣어야해. crushed와 yolo만 한정적으로 넣으면 실제에선 의미없잖아").
세움 높이 하한을 기대−.035에서 STANDING_TOP_MIN(.062)으로 내린다(상한·누움은 그대로). 문자열 일치 패치(기준 줄 정확히 1번).
사용: patch_standing_min.py <입력 search_spin> <출력>"""
import sys
src, dst = sys.argv[1], sys.argv[2]
s = open(src, encoding='utf-8').read()


def rep(old, new):
    global s
    n = s.count(old)
    assert n == 1, f'기준 줄 {n}번: {old[:70]!r}'
    s = s.replace(old, new)


# 1. 상수·도우미(ITEM_TOP 바로 뒤)
rep("""    'chocoemong190_matcha': dict(standing=0.118, lying=0.045),
}
""", """    'chocoemong190_matcha': dict(standing=0.118, lying=0.045),
}
# CRUSHED-CAND-02(12-11 사용자: 세운 채 찌그러진 물품도 기본으로 찾음): 세움 꼭대기 하한 = min(기대−top_tol, 이 값).
# 근거 artifacts/crushed_candidate_v1/lowtop(원주 20회차를 세움 찾기로 판정): 세운 찌그러짐 꼭대기 p5 콜라2 .078·초코2 .068 → .062면 99 %
# 통과(지금 .098/.083은 0 %). 누운 정상 물품 꼭대기 p95 ≤ .059 → .062면 세움 후보 0~1.2 %(하한 .02면 70~100 %가 세움 후보가 되어
# 세움 집기 높이(꼭대기−.012 ≈ .04)로 누운 물품을 잡으려 함). 자동 교사 실제 14회차: 대상 밖 후보 장 .098 26 → .065 27 → .02 42(바닥 전선 .03~.06).
STANDING_TOP_MIN = 0.062


def item_top_lim(item, orientation, tol, standing_min=STANDING_TOP_MIN):
    \"\"\"물품 꼭대기 높이 허용 (하한, 상한) 또는 None. 세움 하한만 찌그러짐을 위해 standing_min까지 내림.\"\"\"
    exp = ITEM_TOP.get(item, {}).get(orientation) if item else None
    if exp is None:
        return None
    lo = exp - tol
    if orientation == 'standing':
        lo = min(lo, standing_min)
    return max(0.02, lo), exp + tol
""")

# 2. 인자
rep("""    ap.add_argument('--top-tol', type=float, default=0.035, help='물품 꼭대기 높이 허용 오차(m)')""",
    """    ap.add_argument('--top-tol', type=float, default=0.035, help='물품 꼭대기 높이 허용 오차(m)')
    ap.add_argument('--standing-top-min', type=float, default=STANDING_TOP_MIN,
                    help=f'세운 물품 꼭대기 하한(m, 기본 {STANDING_TOP_MIN}: 세운 채 찌그러진 물품 포함). .02 = 하한 없음(누운 물품도 세움 후보)')""")

# 3. look(): 한계 설정·다시 확인
rep("""        saved = {k: getattr(OAR, k) for k in ('TOP_MIN', 'TOP_MAX')}
        OAR.TOP_MIN, OAR.TOP_MAX = max(0.02, exp - a.top_tol), exp + a.top_tol""",
    """        saved = {k: getattr(OAR, k) for k in ('TOP_MIN', 'TOP_MAX')}
        lo_top, hi_top = item_top_lim(a.item, a.orientation, a.top_tol, a.standing_top_min)   # CRUSHED-CAND-02
        OAR.TOP_MIN, OAR.TOP_MAX = lo_top, hi_top""")
rep("""                if top is None or abs(top - exp) > a.top_tol:
                    return None, f'덩어리 꼭대기 {top} m ≠ {a.item} {a.orientation} {exp} m', res""",
    """                if top is None or not lo_top <= top <= hi_top:
                    return None, f'덩어리 꼭대기 {top} m가 {a.item} {a.orientation} 범위 {lo_top:.3f}~{hi_top:.3f} m 밖', res""")

# 4. with_limits(gather: 확인·다시 재기)
rep("""            exp = ITEM_TOP.get(a.item, {}).get(a.orientation) if a.item else None
            new = {} if exp is None else dict(TOP_MIN=max(0.02, exp - a.top_tol), TOP_MAX=exp + a.top_tol)""",
    """            lim = item_top_lim(a.item, a.orientation, a.top_tol, a.standing_top_min)   # CRUSHED-CAND-02
            new = {} if lim is None else dict(TOP_MIN=lim[0], TOP_MAX=lim[1])""")

# 5. 집기 안내: 낮은 꼭대기는 찌그러짐으로 봄(집는 높이는 원래대로 잰 꼭대기−.012)
rep("""        print(f'대상 odom ({t[0]:.3f},{t[1]:.3f})(앞면→중심 보정), 높이 {top * 100:.1f} cm → 정면 회전""",
    """        if a.orientation == 'standing' and top < exp_top - a.top_tol:   # CRUSHED-CAND-02
            print(f'꼭대기 {top * 100:.1f} cm < 기대 {exp_top * 100:.1f}−{a.top_tol * 100:.1f} cm → 세운 채 찌그러진 물품으로 봄(집는 높이는 잰 꼭대기−1.2 cm)', flush=True)
            RUNLOG.append(dict(crushed_standing=dict(top=round(top, 4), exp=exp_top, lo=round(item_top_lim(a.item, a.orientation, a.top_tol, a.standing_top_min)[0], 4))))
        print(f'대상 odom ({t[0]:.3f},{t[1]:.3f})(앞면→중심 보정), 높이 {top * 100:.1f} cm → 정면 회전""")

open(dst, 'w', encoding='utf-8').write(s)
print('ok', dst)
