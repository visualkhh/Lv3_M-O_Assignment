"""ALIGN-LOOK-01 Lv3 사후 검토 조건 1·2(12-13): 다시 보기 자세 근거 = j1-DIAG C2 a 0 p2(정면→보기), x .275·.29·.305만 ok.
다시 보기 직전 물품 link1 x(gx)가 [.275, .305] 밖이면 보기 자세로 가지 않고 예전처럼(다시 보기 없이) 잡음 — RUNLOG lying_align에 skip_range 기록.
입력 artifacts/align_look_v1/search_spin.py(707878ef) → 출력."""
import sys
src, dst = sys.argv[1], sys.argv[2]
s = open(src).read()

def rep(old, new):
    global s
    assert s.count(old) == 1, (old[:90], s.count(old))
    s = s.replace(old, new)

rep("""ALIGN_SHIFT_MAX = 0.03  # ALIGN-LOOK-01(Claude 제안값): 내리기 전 다시 본 중심이 앞 잰 중심과 이보다 멀면 그 자리에서 안 잡음(J1 또는 14)
""", """ALIGN_SHIFT_MAX = 0.03  # ALIGN-LOOK-01 — Claude 제안값(Lv3 조건 2: 실측 근거 아님): 내리기 전 다시 본 중심이 앞 잰 중심과 이보다 멀면 그 자리에서 안 잡음(J1 또는 14)
ALIGN_X_RANGE = (0.275, 0.305)   # ALIGN-LOOK-01 Lv3 조건 1: 다시 보기 자세 근거 j1-DIAG C2(c2.json ef22bb58) a 0 p2(정면→보기) ok인 x(.275·.29·.305)만. 밖이면 다시 보기 생략
""")
rep("""        if J1 is None and getattr(a, 'lying_align_look', False):
""", """        if J1 is None and getattr(a, 'lying_align_look', False) and not (ALIGN_X_RANGE[0] <= gx <= ALIGN_X_RANGE[1]):
            # Lv3 조건 1: C2 근거 x 범위 밖 → 보기 자세로 가지 않고 예전처럼(다시 보기 없이) 잡음
            RUNLOG.append(dict(lying_align=dict(result='skip_range', gx=round(gx, 4), gy=round(gy, 4), x_range=list(ALIGN_X_RANGE),
                                                why='다시 보기 자세 근거(C2 a 0 p2) x 범위 밖 → 다시 보기 생략')))
            print(f'[누운 물품] 다시 보기 생략: 물품 link1 x {gx:.3f} m가 근거 범위 {ALIGN_X_RANGE[0]}~{ALIGN_X_RANGE[1]} 밖(C2) → 예전처럼 잡음', flush=True)
        elif J1 is None and getattr(a, 'lying_align_look', False):
""")
rep("""            al = dict(shift_max=ALIGN_SHIFT_MAX, before=[round(t[0], 4), round(t[1], 4)], variant_before=variant)
""", """            al = dict(shift_max=ALIGN_SHIFT_MAX, shift_max_src='Claude 제안값', before=[round(t[0], 4), round(t[1], 4)], variant_before=variant,
                      gx=round(gx, 4), x_range=list(ALIGN_X_RANGE))
            t_al = mono()
""")
rep("""            save_photo('lyingalign', 'item', dict(action=sta['action'], width_max=None if ma is None else ma['width_max']))
""", """            save_photo('lyingalign', 'item', dict(action=sta['action'], width_max=None if ma is None else ma['width_max']))
            al['look_s'] = round(mono() - t_al, 2)   # Lv3 조건 4: 다시 보기(팔 보기 자세+잼) 실제 시간
""")
open(dst, 'w').write(s)
print('ok')
