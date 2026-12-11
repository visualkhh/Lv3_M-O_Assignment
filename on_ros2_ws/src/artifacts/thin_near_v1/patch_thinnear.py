"""THIN-NEAR-01 패치(사용자 12-11 "네, 넣어" — 가까이서 뺀 라이다 점을 따로 세고 위치 남기기). 기록만, 동작은 같다.
- LIDAR-CLUSTER-01 thin_lidar는 뺀 점 전체 수만 셌다. 1.9 m보다 먼 점은 이웃 간격 > .03이라 모두 빠지므로 숫자가 커서(103100: 평균 243/번)
  가까이에서 실제 가는 물체를 뺐는지 알 수 없었다(Lv3 12-11 다음 수정 때 넣을 것 (1)).
- 1.5 m 안(base 원점 기준)에서 뺀 점은 dropped_near, .6 m 안은 dropped_close로 따로 센다. 각도 순서로 이어진 묶음(이웃 ≤ .03)마다 중심 x·y·점 수·거리·시각·odom을 남긴다(원점에 가까운 순 40개).
- 실행 기록 끝 thin_lidar에 near_r·close_r·near_closest를 더하고, 화면 글에 한 줄 요약을 찍는다.
사용: python3 patch_thinnear.py <기준 search_spin.py(38f15d72 계열)> <출력>"""
import sys
from pathlib import Path

src = Path(sys.argv[1]).read_text()
out = Path(sys.argv[2])


def rep(old, new, s):
    assert s.count(old) == 1, f'기준 판에서 한 번만 나와야 함: {old[:90]!r} ({s.count(old)}번)'
    return s.replace(old, new)


src = rep('''CORR_AHEAD = 0.35    # 운반 중 앞 통로 검사 길이 상한(범퍼 앞, m)
''', '''THIN_NEAR_R = 1.5      # THIN-NEAR-01(12-11 사용자 "네, 넣어"): 이 안(base 원점 기준, m)에서 뺀 점은 따로 세고 위치를 남김
THIN_NEAR_KEEP = 40    # 남기는 묶음 수: 원점에 가까운 순(같은 거리는 나중 것) — 실물 scan 6장에서 1.5 m 안 뺀 묶음은 대부분 1 m 밖 잡음이라 최근 순이면 가까운 것이 밀림
THIN_CLOSE_R = 0.6     # 따로 세는 가까운 거리(m): 회전 궤적(대체로 .3 m 안)·뒤 띠(.4 m까지)보다 넉넉히


def thin_near_groups(x, y, keep, near_r=THIN_NEAR_R, link_d=LIDAR_LINK_D):
    """LIDAR-CLUSTER로 뺀 점(keep False) 중 base 원점에서 near_r 안인 점을 각도 순서로 이어진 묶음(이웃 간격 ≤ link_d)별로
    → [dict(x, y, n, r)]: 묶음 중심 x·y(m), 점 수, 원점 거리. 기록용(판단에 안 씀)."""
    x = np.asarray(x, float)
    y = np.asarray(y, float)
    keep = np.asarray(keep, bool)
    idx = np.flatnonzero(~keep & (np.hypot(x, y) < near_r))
    groups = []
    i = 0
    while i < len(idx):
        j = i
        while (j + 1 < len(idx) and idx[j + 1] == idx[j] + 1
               and float(np.hypot(x[idx[j + 1]] - x[idx[j]], y[idx[j + 1]] - y[idx[j]])) <= link_d):
            j += 1
        g = idx[i:j + 1]
        cx, cy = float(x[g].mean()), float(y[g].mean())
        groups.append(dict(x=round(cx, 3), y=round(cy, 3), n=int(len(g)), r=round(float(np.hypot(cx, cy)), 3)))
        i = j + 1
    return groups


CORR_AHEAD = 0.35    # 운반 중 앞 통로 검사 길이 상한(범퍼 앞, m)
''', src)

src = rep('''    THIN = dict(calls=0, dropped=0, max_dropped=0)   # LIDAR-CLUSTER-01 기록
''', '''    THIN = dict(calls=0, dropped=0, max_dropped=0,   # LIDAR-CLUSTER-01 기록(뺀 점 전체 — 1.9 m 밖 점은 간격 > .03이라 다 들어감)
                dropped_near=0, max_dropped_near=0, calls_with_near=0, dropped_close=0)   # THIN-NEAR-01: THIN_NEAR_R·THIN_CLOSE_R 안에서 뺀 점
    THIN_NEAR = []   # THIN-NEAR-01: 가까이서 뺀 점 묶음(가까운 순 THIN_NEAR_KEEP개)
''', src)

src = rep('''        THIN['calls'] += 1; THIN['dropped'] += nd; THIN['max_dropped'] = max(THIN['max_dropped'], nd)
        return X[keep], Y[keep]
''', '''        THIN['calls'] += 1; THIN['dropped'] += nd; THIN['max_dropped'] = max(THIN['max_dropped'], nd)
        try:   # THIN-NEAR-01(12-11 사용자 "네, 넣어"): 가까이서 뺀 점 따로 세기·위치 남기기 — 기록만, 실패해도 판단은 그대로
            gs = thin_near_groups(X, Y, keep)
            nn = sum(g['n'] for g in gs)
            THIN['dropped_near'] += nn; THIN['max_dropped_near'] = max(THIN['max_dropped_near'], nn)
            THIN['dropped_close'] += sum(g['n'] for g in gs if g['r'] < THIN_CLOSE_R)
            if gs:
                THIN['calls_with_near'] += 1
                try:
                    od = [round(v, 3) for v in pose()]
                except Exception:   # noqa: BLE001
                    od = None
                t = time.strftime('%H:%M:%S')
                THIN_NEAR[:0] = [dict(g, t=t, odom=od) for g in gs]   # 새 것을 앞에 → 같은 거리면 나중 것이 남음(정렬은 안정)
                THIN_NEAR.sort(key=lambda q: q['r'])
                del THIN_NEAR[THIN_NEAR_KEEP:]
        except Exception:   # noqa: BLE001
            pass
        return X[keep], Y[keep]
''', src)

src = rep('''        RUNLOG.append(dict(thin_lidar=dict(THIN, min_pts=LIDAR_MIN_PTS, link_d=LIDAR_LINK_D)))   # LIDAR-CLUSTER-01: 가늘어 뺀 점 수
''', '''        RUNLOG.append(dict(thin_lidar=dict(THIN, min_pts=LIDAR_MIN_PTS, link_d=LIDAR_LINK_D,   # LIDAR-CLUSTER-01: 가늘어 뺀 점 수
                                           near_r=THIN_NEAR_R, close_r=THIN_CLOSE_R,   # THIN-NEAR-01: 가까이서 뺀 점 묶음(가까운 순)
                                           near_closest=list(THIN_NEAR))))
        if THIN['calls']:
            print(f'[라이다] 가늘어서 장애물로 안 본 점: {THIN_CLOSE_R:.1f} m 안 {THIN["dropped_close"]}개·{THIN_NEAR_R:.1f} m 안 {THIN["dropped_near"]}개'
                  f'(검사 {THIN["calls"]}번, 한 번 최대 {THIN["max_dropped_near"]}개) — 위치는 실행 기록 thin_lidar.near_closest(가까운 순)', flush=True)
''', src)

out.write_text(src)
print('패치 완료', out)
