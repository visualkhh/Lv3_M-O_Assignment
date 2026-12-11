#!/usr/bin/env python3
"""FAR-LOOK-01(12-11, 「VLA 261210 2」): search_spin d5056462 → 먼 물품(.90~1.40 m)도 멈춰 카메라를 든 보기 자세로 확인.
원인(미션 105913): 1바퀴째 자리에서 세운 콜라가 1.06 m — 물품 후보 거리 상한 OAR R_MAX .90 밖이라 후보·잘린 의심 모두 아님
→ 한 바퀴(odom 405°) 더 돌고 .30 전진해 .75 m에서 찾음(그만큼 odom 오차가 쌓임).
시야(fov.txt, FK+공장 K, 640×360): 정면 자세는 세운 콜라 꼭대기가 1.0 m부터 화면 위로 잘림, 포켓볼은 .85 m부터.
수거함 보기 자세(정면에서 j4 −.20, FCL 검증된 자세)는 세운 콜라·초코·포켓볼이 .5~1.6 m 모두 화면 안(위 여백 ≥ 66 px).
쓰는 법: python3 patch_far_look.py <입력 search_spin.py> <출력>"""
import sys

src, dst = sys.argv[1], sys.argv[2]
s = open(src, encoding='utf-8').read()


def rep(old, new, n=1):
    global s
    assert s.count(old) == n, (s.count(old), old[:80])
    s = s.replace(old, new)


rep("BIN_LIM = dict(H_MAX=0.30, TOP_MIN=0.10, TOP_MAX=0.26, WIDTH_MIN=0.15, WIDTH_MAX=0.45, R_MIN=0.50, R_MAX=1.35)\n",
    "BIN_LIM = dict(H_MAX=0.30, TOP_MIN=0.10, TOP_MAX=0.26, WIDTH_MIN=0.15, WIDTH_MAX=0.45, R_MIN=0.50, R_MAX=1.35)\n"
    "# FAR-LOOK-01(12-11): 물품 찾기 회전(정면 자세)에서 OAR R_MAX(.90)~ITEM_R_FAR 덩어리는 멈춰 보기 자세(j4 −.20)로 그 자리만 확인.\n"
    "#   근거(artifacts/far_look_v1/fov.txt, FK+공장 K 640×360): 정면 자세는 세운 콜라 꼭대기가 1.0 m부터 화면 위로 잘림.\n"
    "#   보기 자세는 세운 콜라·초코에몽·포켓볼이 .5~1.6 m 모두 화면 안(위 여백 ≥ 66 px) → 1.40은 여유를 둔 값.\n"
    "ITEM_R_FAR = 1.40\n")

# cut_suspect: 위만 잘린 덩어리(기존) + R_MAX~ITEM_R_FAR의 '거리'로만(또는 위 잘림·높이와 함께) 빠진 덩어리
rep("""        W, H = S['info'].width, S['info'].height
        out = []
        for c in f.get('rejected') or []:
            w = set(c.get('why') or [])
            if '화면 가장자리에 걸림' not in w or not w <= {'화면 가장자리에 걸림', '높이'}:
                continue
            x, y, cw, ch = c['roi']      # find_roi가 PAD(8 px)만큼 넓힌 상자: 0·W·H에 닿은 변이 걸린 변
            if not (y == 0 and x > 0 and x + cw < W and y + ch < H):
                continue
            if not (OAR.WIDTH_MIN <= c['width'] <= OAR.WIDTH_MAX and OAR.R_MIN <= c['dist'] <= OAR.R_MAX and c['top'] <= OAR.TOP_MAX):
                continue
""", """        W, H = S['info'].width, S['info'].height
        out = []
        for c in f.get('rejected') or []:
            w = set(c.get('why') or [])
            far = '거리' in w and OAR.R_MAX < c.get('dist', 9) <= ITEM_R_FAR   # FAR-LOOK-01: 멀어서 빠진 것
            edge = '화면 가장자리에 걸림' in w
            if not (edge or far):
                continue
            if not w <= ({'화면 가장자리에 걸림', '높이'} | ({'거리'} if far else set())):
                continue
            if far and not edge and '높이' in w:   # 다 보이는데 높이가 안 맞는 먼 덩어리는 물품 아님(잘려야만 높이를 봐줌)
                continue
            x, y, cw, ch = c['roi']      # find_roi가 PAD(8 px)만큼 넓힌 상자: 0·W·H에 닿은 변이 걸린 변
            if edge and not (y == 0 and x > 0 and x + cw < W and y + ch < H):
                continue
            r_hi = ITEM_R_FAR if far else OAR.R_MAX
            if not (OAR.WIDTH_MIN <= c['width'] <= OAR.WIDTH_MAX and OAR.R_MIN <= c['dist'] <= r_hi and c['top'] <= OAR.TOP_MAX):
                continue
            c = dict(c, far=far)
""")

# cut_look: 먼 의심이면 문구·사진 태그를 나누고, 보기 자세 확인 때만 R_MAX를 ITEM_R_FAR로
rep("""        print(f'[{kind} 잘린 의심] {turned_deg:.0f}°에서 화면 위에 잘린 덩어리(폭 {c0.get("width")} 거리 {c0.get("dist")} 잰 꼭대기 {c0.get("top")}) '
              f'→ 멈춰 카메라를 들어 확인', flush=True)
        save_photo('suspectcut', kind, dict(candidate=c0, turned_deg=round(turned_deg, 1)))""",
    """        far = bool(c0.get('far'))   # FAR-LOOK-01
        t_cl = mono()               # FAR-LOOK-01 Lv3: 의심마다 든 시간(dt_s, 첫 실물 보고)
        what = f'먼 덩어리(.90~{ITEM_R_FAR:.2f} m)' if far else '화면 위에 잘린 덩어리'
        print(f'[{kind} {"먼" if far else "잘린"} 의심] {turned_deg:.0f}°에서 {what}(폭 {c0.get("width")} 거리 {c0.get("dist")} 잰 꼭대기 {c0.get("top")}) '
              f'→ 멈춰 카메라를 들어 확인', flush=True)
        save_photo('suspectfar' if far else 'suspectcut', kind, dict(candidate=c0, turned_deg=round(turned_deg, 1)))""")
rep("""        try:
            res, why, _ = confirm(kind, near=c0['xy'], near_r=0.10, avoid=avoid)
            if res:
                save_photo('found', kind, dict(why=why, target=target_of(res), via='cut_look'))
        finally:
            arm_to(list(FRONT_Q), 3.0, '정면 자세로(잘린 의심 확인 끝)', tol=0.10)""",
    """        r_saved = OAR.R_MAX
        try:
            if far:
                OAR.R_MAX = ITEM_R_FAR   # FAR-LOOK-01: 보기 자세 확인 동안만(그 자리 near .10 안 후보만 봄)
            res, why, _ = confirm(kind, near=c0['xy'], near_r=0.10, avoid=avoid)
            if res:
                save_photo('found', kind, dict(why=why, target=target_of(res), via='far_look' if far else 'cut_look'))
        finally:
            OAR.R_MAX = r_saved
            arm_to(list(FRONT_Q), 3.0, '정면 자세로(잘린 의심 확인 끝)', tol=0.10)""")
rep("""        RUNLOG.append(dict(cut_look=kind, turned_deg=round(turned_deg, 1), candidate=dict(xy=[round(v, 3) for v in c0['xy']], dist=c0.get('dist'),
                           top=c0.get('top'), width=c0.get('width')), confirmed=bool(res), why=why))""",
    """        RUNLOG.append(dict(cut_look=kind, turned_deg=round(turned_deg, 1), candidate=dict(xy=[round(v, 3) for v in c0['xy']], dist=c0.get('dist'),
                           top=c0.get('top'), width=c0.get('width')), confirmed=bool(res), why=why, far=far, dt_s=round(mono() - t_cl, 1)))""")
rep("""                            print(f'[{kind}] 찾음(잘린 의심 → 카메라 들어 확인): {why}, {rnd + 1}바퀴째 {math.degrees(tr.done()):.0f}°', flush=True)""",
    """                            print(f'[{kind}] 찾음({"먼" if cut.get("far") else "잘린"} 의심 → 카메라 들어 확인): {why}, {rnd + 1}바퀴째 {math.degrees(tr.done()):.0f}°', flush=True)""")
rep("""                        print(f'[{kind}] 잘린 의심 확인 안 됨({why}) → 그 자리는 건너뛰고 계속 회전', flush=True)""",
    """                        print(f'[{kind}] {"먼" if cut.get("far") else "잘린"} 의심 확인 안 됨({why}) → 그 자리는 건너뛰고 계속 회전', flush=True)""")
open(dst, 'w', encoding='utf-8').write(s)
print('ok')
