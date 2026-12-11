"""HELD-LIFT-01 패치: 잡았는데 빈손으로 판정하는 문제 보완(사용자 12-11 "네, 고쳐줘").
기존 들기 확인(들기 뒤 손가락 사이 깊이 유효 < .5)은 그대로 두고, 판정을 하나 더 넣는다.
- 잡은 직후(들기 전) 깊이 한 장을 받아 둔다. 들기 뒤 같은 영역의 깊이 유효 비율 변화(dv)를 본다.
  - 손목 카메라와 물품이 같이 올라가면 화면이 거의 같다 → dv ≈ 0.
  - 빈손이면 물품이 바닥에 남아 멀어진다 → dv가 크게 오른다(+.73·+.79).
- 그래서 dv < .25이고 그리퍼가 닫기 목표에 못 미쳐 멈췄으면(g ≥ 목표 + .0005 = 닫기 루프가 '도착'으로 보지 않음) '잡음'으로 본다.
- 빈 값(들기 전 프레임 없음·그리퍼 값 없음·NaN)이면 비교하지 않는다(기존 판정 그대로).
사용: python3 patch_heldlift.py <기준 search_spin.py> <출력 search_spin.py>"""
import sys
from pathlib import Path

src = Path(sys.argv[1]).read_text()
out = Path(sys.argv[2])


def rep(old, new, s):
    assert s.count(old) == 1, f'기준 판에서 한 번만 나와야 함: {old[:80]!r} ({s.count(old)}번)'
    return s.replace(old, new)


# 1) 모듈 상수·함수(held_after_lift 바로 뒤)
src = rep('''def held_after_lift(grip_held, lh):
    """들기 확인이 True일 때만 잡음으로 바꿈. None(unknown)·False면 그리퍼 판정 그대로."""
    return True if lh is True else grip_held
''', '''def held_after_lift(grip_held, lh):
    """들기 확인이 True일 때만 잡음으로 바꿈. None(unknown)·False면 그리퍼 판정 그대로."""
    return True if lh is True else grip_held


# HELD-LIFT-01(12-11, 사용자 "네, 고쳐줘"): 잡은 직후(들기 전)와 들기 뒤 같은 영역의 깊이 유효 비율을 비교한다.
#   12-10~11 실물 12회(480·360): 잡음 10회의 변화는 −.02~+.01이었고, 빈손 2회(144026·205911)는 +.73·+.79였다.
#   093130(360, 캔이 화면 아래쪽): 들기 뒤 유효 .72라 옛 기준(< .5)으로는 빈손 오판이었지만, 변화는 −.02라 잡음이다.
#   그리퍼(콜라): 목표 관절 .0033(A표 44.1 mm). 빈손 2회는 .0036(목표 도착 — 닫기 루프가 |g−목표| < .0005에서 멈춤)이었고,
#   잡음 10회는 .0039 이상이었다. 손가락 사이가 비면 목표까지 닫히므로, 이 조건으로 '허공을 쥔 채 화면이 안 바뀜'을 거른다.
LIFT_DV_MAX = 0.25         # 들기 전→뒤 유효 비율 변화가 이보다 작으면 화면이 그대로(물품이 카메라와 같이 올라감)
GRIP_REACHED_TOL = 0.0005  # grip_close_g3가 '목표 도착'으로 멈추는 관절 차이와 같음(이만큼 못 미쳐 멈춰야 손가락 사이에 뭔가 있음)
GRIP_LAST = {}             # grip_close_g3가 남기는 마지막 그리퍼 관절·목표(HELD-LIFT-01 비교용)


def region_valid_frac(depth_mm, region):
    """깊이 한 장의 영역(x0,x1,y0,y1 비율) 안 유효(>0) 비율. 영역이 비면 None."""
    d = np.asarray(depth_mm)
    H, W = d.shape[:2]
    r = d[int(region[2] * H):int(region[3] * H), int(region[0] * W):int(region[1] * W)]
    return round(float((r > 0).mean()), 3) if r.size else None


def lift_unchanged_held(frac_before, frac_after, g, tgt, dv_max=LIFT_DV_MAX, tol=GRIP_REACHED_TOL):
    """HELD-LIFT-01: (들기 뒤 − 들기 전) 유효 비율 < dv_max이고 그리퍼가 목표 + tol 이상에서 멈췄으면 True(들려 있음).
    값이 하나라도 None·NaN이면 None(비교 안 함, 기존 판정 그대로)."""
    vals = (frac_before, frac_after, g, tgt)
    if any(v is None for v in vals):
        return None
    try:
        if not all(math.isfinite(float(v)) for v in vals):
            return None
    except (TypeError, ValueError):
        return None
    return bool((frac_after - frac_before) < dv_max and g >= tgt + tol)
''', src)

# 2) grip_close_g3: 마지막 관절·목표를 남김
src = rep('''        tgt = max(GRIP_CLOSED, gap_to_joint(width - 0.010))
        print(f'  그리퍼 닫기(G3): 물품 폭''', '''        tgt = max(GRIP_CLOSED, gap_to_joint(width - 0.010))
        GRIP_LAST.clear()   # HELD-LIFT-01: 이번 닫기 값만 비교에 씀
        print(f'  그리퍼 닫기(G3): 물품 폭''', src)
src = rep('''        gap = table_gap(grip_table, g)
        gap_old = joint_to_gap(g) if g is not None else None
''', '''        GRIP_LAST.update(g=g, tgt=tgt)   # HELD-LIFT-01
        gap = table_gap(grip_table, g)
        gap_old = joint_to_gap(g) if g is not None else None
''', src)

# 3) grasp_tail: 잡은 직후(들기 전) 깊이 한 장
src = rep('''            held = grip_close_g3(grip_w)
            save_photo('grasp', 'item', dict(held_reference_only=held))
            arm_to(jl, 2.5, '5/들기', tol=0.25)
''', '''            held = grip_close_g3(grip_w)
            save_photo('grasp', 'item', dict(held_reference_only=held))
            t_g = max((stamp_s(x) for x in S['depth']), default=float('-inf'))   # HELD-LIFT-01: 잡은 직후 받은 깊이보다 늦은 것
            dl_b, d_before = time.monotonic() + 1.0, None
            while d_before is None and time.monotonic() < dl_b:
                spin(0.05)
                d_before = fresh_after(list(S['depth']), t_g, stamp_s)
            if d_before is None:
                print('들기 전 깊이: 1 s 안에 새 프레임이 안 옴 → 들기 전후 비교 안 함', flush=True)
            arm_to(jl, 2.5, '5/들기', tol=0.25)
''', src)

# 4) 들기 뒤: 기존 판정 + 들기 전후 비교
src = rep('''            RUNLOG.append(dict(lift_check=dict(grip_held=held, depth_valid=lfrac, lift_held='unknown' if lh is None else lh)))
            if lh and not held:
                print(f'그리퍼 간격으로는 빈손이지만 들어 올린 뒤 손가락 사이 깊이 유효 {lfrac}(< {LIFT_VALID_MAX}) → 물품이 들려 있음(눌리는 빈 캔 등)', flush=True)
''', '''            lh_old, fb, dv, lu = lh, None, None, None
            if d_new is not None and d_before is not None:
                try:
                    inf_ = S['info']
                    reg = lift_region_for(inf_.k, inf_.width, inf_.height, CS)
                    fb = region_valid_frac(img_array(d_before), reg)
                    dv = None if fb is None or lfrac is None else round(lfrac - fb, 3)
                    lu = lift_unchanged_held(fb, lfrac, GRIP_LAST.get('g'), GRIP_LAST.get('tgt'))
                except Exception as e:   # noqa: BLE001
                    print(f'들기 전후 깊이 비교 오류 {e} → 비교 안 함', flush=True)
            if lu and lh is not True:
                lh = True
            g_l, t_l = GRIP_LAST.get('g'), GRIP_LAST.get('tgt')
            RUNLOG.append(dict(lift_check=dict(grip_held=held, depth_valid=lfrac, lift_held='unknown' if lh is None else lh,
                                               lift_held_old='unknown' if lh_old is None else lh_old, depth_valid_before=fb, dv=dv,
                                               grip_over_tgt=None if g_l is None or t_l is None else round(g_l - t_l, 4),
                                               unchanged_held='unknown' if lu is None else lu)))
            if lh_old and not held:
                print(f'그리퍼 간격으로는 빈손이지만 들어 올린 뒤 손가락 사이 깊이 유효 {lfrac}(< {LIFT_VALID_MAX}) → 물품이 들려 있음(눌리는 빈 캔 등)', flush=True)
            elif lu and not lh_old and not held:
                print(f'그리퍼 간격으로는 빈손이지만 들기 전후 깊이 유효 {fb}→{lfrac}(변화 {dv:+.2f} < {LIFT_DV_MAX})로 화면이 그대로이고 '
                      f'그리퍼가 목표보다 {(g_l - t_l):.4f} 덜 닫혀 멈춤 → 물품이 같이 들림(HELD-LIFT-01)', flush=True)
''', src)

# 5) 교사 기록에 들기 전 값도
src = rep('''            af_lift(dict(held=held, lift_held=lh, depth_valid=lfrac), keep=keep_rec)''',
          '''            af_lift(dict(held=held, lift_held=lh, depth_valid=lfrac, depth_valid_before=fb, dv=dv), keep=keep_rec)''', src)

out.write_text(src)
print('패치 완료', out)
