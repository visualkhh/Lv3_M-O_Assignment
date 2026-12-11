"""LIDAR-CLUSTER-01 패치(사용자 12-11 "라이다의 어느정도 군집이 생겨야 장애물로 인식하게 하자 너무 얇은건 인식하지않게").
- 라이다 점은 각도 순서대로 이웃 점과 3 cm 안으로 이어진 덩어리가 3점 이상일 때만 장애물로 본다.
  - 라이다는 .0157 rad(0.9°)마다 점을 찍는다(12-11 Pi /scan angle_increment).
  - 그래서 .3 m 거리에서는 폭 약 9 mm, .5 m에서는 약 1.6 cm보다 가는 것을 무시한다.
- 쓰는 곳: scan_xy()를 쓰는 회전 궤적 검사(sweep_gap), 막혔을 때 후진·회전 계획(relocate), 운반 우회, 뒤 띠(rear_gap).
- 예외: 운반 중 앞 통로 corridor_hits는 점 1개도 센다. 12-09 시험에서 든 물품이 정면을 가려 봉 가장자리만 보인 일이 있어서이고, 사용자에게 따로 묻는다.
  - 기록용 scan 그림(scan_snapshot)은 모든 점을 저장하고, 뺀 점은 따로 표시한다.
- 정렬점 재고정 기록(Lv3 12-11 찬성): 기준 scan(ref_capture)과 정렬점 재고정 scan(bin_reloc)의 정합 입력(점·odom)을 JSON으로 저장한다(재생용).
  정렬점 사진(binalign) 옆에 scan 그림(binalign_<run>_scan.png/json)을 둔다.
사용: python3 patch_lidarcluster.py <기준 search_spin.py> <출력>"""
import sys
from pathlib import Path

src = Path(sys.argv[1]).read_text()
out = Path(sys.argv[2])


def rep(old, new, s):
    assert s.count(old) == 1, f'기준 판에서 한 번만 나와야 함: {old[:90]!r} ({s.count(old)}번)'
    return s.replace(old, new)


# 1) 모듈 함수: 덩어리 거르기
src = rep('''CORR_AHEAD = 0.35    # 운반 중 앞 통로 검사 길이 상한(범퍼 앞, m)
''', '''# LIDAR-CLUSTER-01(12-11 사용자 "라이다의 어느정도 군집이 생겨야 장애물로 인식하게 하자 너무 얇은건 인식하지않게"):
#   라이다 .0157 rad(0.9°)/점(12-11 Pi /scan angle_increment) → 3점 덩어리 = 폭 ≥ 2×r×.0157(.3 m 9 mm, .5 m 1.6 cm).
#   094957: 운반 회전이 차체 뒤 모서리 점 1개(사진 때 1개·0개)로 두 번 멈춤 → 끊어 돈 동안 odom 오차가 쌓임.
LIDAR_MIN_PTS = 3      # 이웃 간격 ≤ LIDAR_LINK_D로 이어진 점이 이만큼 모여야 장애물(Pi 정지 판단도 ±20° 안 3번째 가까운 점)
LIDAR_LINK_D = 0.03    # 같은 덩어리로 볼 이웃 점 간격(m) — 1 m에서 점 간격 1.6 cm


def lidar_cluster_keep(x, y, min_pts=LIDAR_MIN_PTS, link_d=LIDAR_LINK_D):
    """각도 순서 점(x, y) → 남길 점 표시(bool 배열). 앞뒤 이웃과 link_d 이하로 이어진 덩어리 크기 ≥ min_pts만 True.
    마지막 점과 첫 점도 이웃(한 바퀴). 점이 없으면 빈 배열, min_pts ≤ 1이면 모두 True."""
    x = np.asarray(x, float)
    y = np.asarray(y, float)
    n = len(x)
    if n == 0:
        return np.zeros(0, bool)
    if min_pts <= 1:
        return np.ones(n, bool)
    link = np.hypot(np.roll(x, -1) - x, np.roll(y, -1) - y) <= link_d   # link[i]: i와 i+1(마지막은 0) 이어짐
    if n == 1:
        link[:] = False
    if link.all():
        return np.full(n, n >= min_pts)
    s = (int(np.flatnonzero(~link)[0]) + 1) % n     # 끊긴 곳 다음 점부터 한 바퀴
    order = np.roll(np.arange(n), -s)
    keep = np.zeros(n, bool)
    start = 0
    for i in range(n):
        if not link[order[i]]:
            if i - start + 1 >= min_pts:
                keep[order[start:i + 1]] = True
            start = i + 1
    return keep


CORR_AHEAD = 0.35    # 운반 중 앞 통로 검사 길이 상한(범퍼 앞, m)
''', src)

# 2) scan_xy: 기본은 덩어리 거름, raw=True면 모든 점
src = rep('''    def scan_xy():
        s = S['scan']
        r = np.asarray(s.ranges, float)
        ang = s.angle_min + np.arange(len(r)) * s.angle_increment
        ok = np.isfinite(r) & (r > s.range_min) & (r <= s.range_max)
        T = tf_to_mat(buf.lookup_transform('base_footprint', s.header.frame_id, Time(), timeout=Duration(seconds=0.3)))
        x, y = r[ok] * np.cos(ang[ok]), r[ok] * np.sin(ang[ok])
        return T[0][0] * x + T[0][1] * y + T[0][3], T[1][0] * x + T[1][1] * y + T[1][3]
''', '''    THIN = dict(calls=0, dropped=0, max_dropped=0)   # LIDAR-CLUSTER-01 기록

    def scan_xy(raw=False):
        """지금 scan → base_footprint 점(X, Y), 각도 순서. 기본은 LIDAR-CLUSTER-01로 가는 점(덩어리 < LIDAR_MIN_PTS)을 뺌.
        raw=True면 모든 점(기록 그림·운반 앞 통로용)."""
        s = S['scan']
        r = np.asarray(s.ranges, float)
        ang = s.angle_min + np.arange(len(r)) * s.angle_increment
        ok = np.isfinite(r) & (r > s.range_min) & (r <= s.range_max)
        T = tf_to_mat(buf.lookup_transform('base_footprint', s.header.frame_id, Time(), timeout=Duration(seconds=0.3)))
        x, y = r[ok] * np.cos(ang[ok]), r[ok] * np.sin(ang[ok])
        X, Y = T[0][0] * x + T[0][1] * y + T[0][3], T[1][0] * x + T[1][1] * y + T[1][3]
        if raw:
            return X, Y
        keep = lidar_cluster_keep(X, Y)
        nd = int((~keep).sum())
        THIN['calls'] += 1; THIN['dropped'] += nd; THIN['max_dropped'] = max(THIN['max_dropped'], nd)
        return X[keep], Y[keep]
''', src)

# 3) scan_snapshot: 모든 점 저장 + 뺀 점 따로
src = rep('''        try:
            X, Y = scan_xy()
            keep = (np.abs(X) < 1.5) & (np.abs(Y) < 1.5)
            jp = os.path.join(d, base + '_scan.json')
            with open(jp, 'w') as f:
                json.dump(dict(frame='base_footprint(앞 +x, 왼 +y)', foot=FOOT, mark=mark,
                               points=[[round(float(x), 3), round(float(y), 3)] for x, y in zip(X[keep], Y[keep])]), f)
''', '''        try:
            X, Y = scan_xy(raw=True)   # 기록은 모든 점, LIDAR-CLUSTER-01로 뺀 점은 thin에 따로
            thin = ~lidar_cluster_keep(X, Y)
            keep = (np.abs(X) < 1.5) & (np.abs(Y) < 1.5)
            jp = os.path.join(d, base + '_scan.json')
            with open(jp, 'w') as f:
                json.dump(dict(frame='base_footprint(앞 +x, 왼 +y)', foot=FOOT, mark=mark,
                               points=[[round(float(x), 3), round(float(y), 3)] for x, y in zip(X[keep], Y[keep])],
                               thin=[[round(float(x), 3), round(float(y), 3)] for x, y in zip(X[keep & thin], Y[keep & thin])],
                               cluster=dict(min_pts=LIDAR_MIN_PTS, link_d=LIDAR_LINK_D)), f)
''', src)
src = rep('''            for x, y in zip(X, Y):
                if abs(x) < 1.0 and abs(y) < 1.0:
                    u, v = uv(x, y)
                    cv2.circle(img, (u, v), 1, (120, 120, 120), -1)
''', '''            for x, y, th in zip(X, Y, thin):
                if abs(x) < 1.0 and abs(y) < 1.0:
                    u, v = uv(x, y)
                    cv2.circle(img, (u, v), 1, (0, 200, 255) if th else (120, 120, 120), -1)   # 주황 = 가늘어 장애물로 안 봄
''', src)

# 4) 운반 앞 통로는 모든 점(예외, 사용자에게 따로 물음)
src = rep('''        Pi(3번째 최소)와 달리 점 1개도 셈: 든 물품이 정면을 가려 봉 가장자리만 보일 때 대비(12-09 시험에서 발견)."""
        X, Y = scan_xy()
''', '''        Pi(3번째 최소)와 달리 점 1개도 셈: 든 물품이 정면을 가려 봉 가장자리만 보일 때 대비(12-09 시험에서 발견).
        LIDAR-CLUSTER-01(12-11)의 덩어리 거르기는 여기 안 씀(raw) — 바꿀지는 사용자 결정."""
        X, Y = scan_xy(raw=True)
''', src)

# 5) 정렬점 재고정 재생 기록
src = rep('''        RUNLOG.append(dict(bin_ref=dict(n_pts=0 if pts is None else len(pts), n_bin=REF[0]['n_bin'], ok=REF[0]['ok'], need=BIN_REF_MIN)))
''', '''        RUNLOG.append(dict(bin_ref=dict(n_pts=0 if pts is None else len(pts), n_bin=REF[0]['n_bin'], ok=REF[0]['ok'], need=BIN_REF_MIN)))
        scan_rec('binref', pts, P, B=dict(center=list(B['center']), n=list(B['n'])), n_bin=REF[0]['n_bin'])   # 정렬점 재고정 재생용(12-11)
''', src)
src = rep('''            D = NS.se2_inv(ref['P']) @ P
            T, rms, frac = icp_remote(ref['pts'], pts, NS.se2_xyth(D))
''', '''            D = NS.se2_inv(ref['P']) @ P
            T, rms, frac = icp_remote(ref['pts'], pts, NS.se2_xyth(D))
            scan_rec('binreloc', pts, P, ref_P=np.asarray(ref['P']).tolist(), T=None if T is None else np.asarray(T).tolist(), rms=rms, frac=frac)
''', src)
src = rep('''    def ref_capture(B):
''', '''    def scan_rec(tag, pts, P, **extra):
        """정합 입력(base 점·그 시각 odom SE2)을 사진 폴더에 JSON으로(재생용, 12-11 Lv3 찬성). 실패해도 동작은 계속."""
        try:
            if a.no_photo or pts is None:
                return
            fn = os.path.join(photo_dir(), f'{tag}_{RUN_ID[0]}.json')
            with open(fn, 'w') as f:
                json.dump(dict(tag=tag, run=RUN_ID[0], t=time.strftime('%Y-%m-%dT%H:%M:%S'), pts=np.asarray(pts).round(4).tolist(),
                               P=np.asarray(P).round(6).tolist(), **extra), f, default=float)
            RUNLOG.append(dict(scan_rec=fn))
        except Exception as e:   # noqa: BLE001
            print(f'[기록] {tag} scan 저장 실패 {e!r}', flush=True)

    def ref_capture(B):
''', src)
src = rep('''        save_photo('binalign', 'bin', dict(reloc=why_rl, how=how))
''', '''        save_photo('binalign', 'bin', dict(reloc=why_rl, how=how))
        try:   # 12-11: 정렬점 라이다 그림(재생·원인 확인용). 기록만, 실패해도 동작은 계속
            if not a.no_photo:
                scan_snapshot(photo_dir(), f'binalign_{RUN_ID[0]}')
        except Exception as e:   # noqa: BLE001
            print(f'[기록] 정렬점 scan 그림 실패 {e!r}', flush=True)
''', src)

# 6) 끝 요약에 거른 점 수
src = rep('''            af_exit(code)
        guard_map_save()
''', '''            af_exit(code)
        guard_map_save()
        RUNLOG.append(dict(thin_lidar=dict(THIN, min_pts=LIDAR_MIN_PTS, link_d=LIDAR_LINK_D)))   # LIDAR-CLUSTER-01: 가늘어 뺀 점 수
''', src)

out.write_text(src)
print('패치 완료', out)
