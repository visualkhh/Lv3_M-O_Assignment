"""TRASH-GRASP O4 가짜 시험 — pi/lying_pick.py(깊이 렌더 + 가짜 ctx, 로봇·ROS 0). 실행: python3 이 파일."""
import math
import os
import sys


HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'pi'))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.abspath(os.path.join(HERE, '..', '..')))   # lessons/13-react: orbit_auto_roi(바닥 맞춤)
import lying_grasp as LG  # noqa: E402
import lying_pick as LP  # noqa: E402
import orbit_auto_roi as OAR  # noqa: E402
from lying_render import frames_for  # noqa: E402

FAILS = []
def check(name, cond, info=''):
    print(('PASS ' if cond else 'FAIL ') + name + ('' if cond else f'  {info}'))
    if not cond:
        FAILS.append(name)


COKE = lambda c, deg: ('cyl', c, deg, .02625, .133)  # noqa: E731
ITEM = (1.0, 0.0)

# ---- L1 깊이 한 장 → 끝에서 본 누운 콜라 ----
fr = frames_for((0.5, 0.0), ITEM, COKE(ITEM, 0.))
m, why = LP.frame_measure(*fr[0], ITEM, (0.45, 0.0), OAR.fit_floor)
check('L1 한 장 잰 값 있음', m is not None, why)
check('L1 끝에서 본 width_max ≈ .0525', m is not None and abs(m['width_max'] - .0525) < .006, m and m['width_max'])
check('L1 높이 ≈ .0525', m is not None and abs(m['H'] - .0525) < .006, m and m['H'])
check('L1 사각형 가운데가 중심 ±3 cm', m is not None and math.dist(m['centre_rect'], ITEM) < .03, m and m['centre_rect'])

# ---- L2 옆에서 본 누운 콜라: 긴 축 방향 맞음 ----
fs = frames_for((1.0, -0.5), ITEM, COKE(ITEM, 0.))
ms, _ = LP.measure_frames(fs, ITEM, (1.0, -0.55), OAR.fit_floor)
check('L2 옆에서 본 긴 축 ≈ 0°(±10°)', ms is not None and LG.fold_angle_deg(0., ms['th1']) < 10, ms and math.degrees(ms['th1']))
check('L2 옆에서 본 긴 변 ≈ .133', ms is not None and abs(ms['L1'] - .133) < .015, ms and ms['L1'])

# ---- L3 합치기: 축 θ 원형 평균 ----
mk = lambda th: dict(H=.05, width_max=.05, width_mid=.05, L1=.13, S1=.05, th1=th, centre_rect=[1, 0], cam_xy=[0, 0], from_xy=[0, 0])  # noqa: E731
cm = LP.combine_meas([mk(.02), mk(math.pi - .02), None])
check('L3 θ .02와 π−.02 → 축 0 근처(π/2 아님)', min(cm['th1'], math.pi - cm['th1']) < .01, cm['th1'])
check('L3 None 장 빼고 2장', cm['n'] == 2)
check('L3 모두 None이면 None', LP.combine_meas([None, None]) is None)

# ---- L4 창 맞추기 거리 ----
check('L4 콜라 .29 → 0', LP.window_dx(.29, 'coke250_lying') == 0.)
check('L4 콜라 .31 → +.02 전진', abs(LP.window_dx(.31, 'coke250_lying') - .02) < 1e-9)
check('L4 콜라 .27 → −.02 후진', abs(LP.window_dx(.27, 'coke250_lying') + .02) < 1e-9)
check('L4 포켓볼 .3215(여유 .0025 주면) → 0', LP.window_dx(.3215, 'pokeball_lying', tol=.0025) == 0.)
check('L4 기본 여유 0(O2 창 그대로)', LP.WIN_TOL == 0.)
check('L4 포켓볼 .325 → +.005', abs(LP.window_dx(.325, 'pokeball_lying') - .005) < 1e-9)
check('L4 기본 여유로 포켓볼 .3215 → 맞추기', LP.window_dx(.3215, 'pokeball_lying') != 0.)
check('L4 여유 0이면 포켓볼 .3215 → 맞추기', LP.window_dx(.3215, 'pokeball_lying', tol=0.) != 0.)
g, _ = LG.grasp_params('pokeball_lying', .3215, 0., -.101, tol=.0025)
check('L4 grasp_params 여유 적용·잡기 폭 .0528', g is not None and g['grip_w'] == .0528 and g['win_tol'] == .0025, g)
check('L4 grasp_params 여유 0이면 .3215 거부', LG.grasp_params('pokeball_lying', .3215, 0., -.101)[0] is None)


# ---- L5 흐름(가짜 ctx) ----
class Ctx:
    def __init__(self, item, first, end_views, spots_ok=(True, True)):
        self.item, self.standoff_base, self.fit_floor = item, .328, OAR.fit_floor
        self._first, self._views, self._spots_ok = first, list(end_views), list(spots_ok)
        self.xy, self.yaw = (1.0, -0.55), math.pi / 2
        self.calls = []

    def pose(self):
        return (self.xy[0], self.xy[1], self.yaw)

    def frames(self):
        return self._first

    def go_spot(self, sp):
        ok = self._spots_ok.pop(0)
        self.calls.append(('go', round(sp[0], 3), round(sp[1], 3), ok))
        if ok:
            self.xy, self.yaw = sp[:2], sp[2]
        return ok, None if ok else '본 바닥 길 없음(가짜)'

    def look(self, centre):
        self.calls.append(('look', centre))
        v = self._views.pop(0) if self._views else []
        if v and v[0][2] is not None:     # 그 장을 찍은 자리로 차체를 둠(닫는 방향 기준 = 차체 중심 → 물품)
            T = v[0][2]
            self.xy = (float(T[0][3]), float(T[1][3]))
        return v, True, 'ok'

    def rotate(self, deg):
        self.calls.append(('rot', deg))

    def log(self, msg):
        pass

    def photo(self, tag, extra=None):
        self.calls.append(('photo', tag))


side = fs                                                 # 옆에서 본 장(처음 찾을 때)
end_ok = frames_for((1.0 - .38, 0.0), ITEM, COKE(ITEM, 0.))                      # 끝 쪽(축을 따라)
end_bad = frames_for((1.0 - .38 * math.cos(math.radians(35)), -.38 * math.sin(math.radians(35))), ITEM, COKE(ITEM, 0.))  # 축과 35°

c = Ctx('coke250', side, [end_ok])
out = LP.run_flow(c, ITEM)
check('L5a 옆 → 끝 쪽 자리 → grasp', out['code'] is None and out['variant'] == 'coke250_lying', (out.get('why'), c.calls))
check('L5a 끝 쪽 자리는 축 선 위(y≈0)', c.calls[0][0] == 'go' and abs(c.calls[0][2]) < .03, c.calls)
check('L5a 중심 ±3 cm', out.get('t') is not None and math.dist(out['t'], ITEM) < .03, out.get('t'))

c = Ctx('coke250', side, [end_ok], spots_ok=(False, True))
out = LP.run_flow(c, ITEM)
check('L5b 첫 자리 길 없음 → 둘째 자리 → grasp', out['code'] is None and [x[3] for x in c.calls if x[0] == 'go'] == [False, True], c.calls)

c = Ctx('coke250', side, [end_ok], spots_ok=(False, False))
out = LP.run_flow(c, ITEM)
check('L5c 두 자리 다 못 감 → 14, 재기 안 함', out['code'] == 14 and not any(x[0] == 'look' for x in c.calls), c.calls)

c = Ctx('coke250', side, [end_bad, end_ok])
out = LP.run_flow(c, ITEM)
rots = [x[1] for x in c.calls if x[0] == 'rot']
check('L5d 끝 자리 폭 큼 → ±15° 돌고 → grasp', out['code'] is None and len(rots) == 1 and abs(abs(rots[0]) - 15) < 1e-9, (out.get('why'), c.calls))
check('L5d 기록: end(turn)·turned(grasp)', [s.get('stage') for s in out['rec']['steps'] if 'stage' in s][-2:] == ['end', 'turned'])

c = Ctx('coke250', side, [end_bad, end_bad])
out = LP.run_flow(c, ITEM)
check('L5e 돌아도 폭 큼 → 14', out['code'] == 14, out.get('why'))

crushed = frames_for((1.0, -0.5), ITEM, ('box', ITEM, 0., .12, .085, .03))
c = Ctx('coke250', crushed, [end_ok])
out = LP.run_flow(c, ITEM)
check('L5f 찌그러진 눕힘(짧은 변 .085) → C 14, 안 움직임', out['code'] == 14 and not any(x[0] == 'go' for x in c.calls), (out.get('why'), out['rec']['steps'][0].get('meas', {}) and out['rec']['steps'][0]['meas'].get('S1')))

c = Ctx('coke250', [], [end_ok])
out = LP.run_flow(c, ITEM)
check('L5g 처음 장 없음 → 14', out['code'] == 14)

c = Ctx('coke250', side, [[], []])
out = LP.run_flow(c, ITEM)
check('L5h 끝 자리에서 점 없음(투명) → 돌고 → 또 없음 → 14', out['code'] == 14 and len([x for x in c.calls if x[0] == 'rot']) == 1, c.calls)

# ---- L6 초코 좁은 면(높이 .050, 닫는 폭 .037) 끝에서 → 좁은 면 변형 ----
CH = ('box', ITEM, 0., .118, .037, .050)
ch_side = frames_for((1.0, -0.5), ITEM, CH)
ch_end = frames_for((1.0 - .38, 0.0), ITEM, CH)
c = Ctx('chocoemong190_choco', ch_side, [ch_end])
out = LP.run_flow(c, ITEM)
check('L6 초코 좁은 면 → choco_lying_narrow grasp', out['code'] is None and out['variant'] == 'choco_lying_narrow', (out.get('why'), out.get('variant')))

# ---- L7 D435가 차체 중심선 왼쪽 .0325(정면 자세 URDF FK): 끝 쪽 자리에서 닫는 방향 기준이 차체면 폭 ≈ 지름, 카메라면 커짐 ----
from lying_render import K as K_, cam_T, render  # noqa: E402
CA, CL, CH, DOWN = .0415, .0325, .277, math.radians(31.7 + 4.35)
bx = 1.0 - .328
cxy = (bx + CA, CL)
T = cam_T((cxy[0], cxy[1], CH), (cxy[0] + CH / math.tan(DOWN), cxy[1], 0.))
fr7 = [(render(T, COKE(ITEM, 0.), noise=.001, seed=i), K_, T) for i in range(4)]
mb, _ = LP.measure_frames(fr7, ITEM, (bx, 0.), OAR.fit_floor)
mc, _ = LP.measure_frames(fr7, ITEM, cxy, OAR.fit_floor)
check('L7 끝 쪽 자리·차체 기준 폭 ≤ W_MAX .060', mb is not None and mb['width_max'] <= LG.W_MAX, mb and mb['width_max'])
check('L7 같은 장·카메라 기준이면 폭 > .060(옛 O1 기준점이면 건너뜀)', mc is not None and mc['width_max'] > LG.W_MAX, mc and mc['width_max'])

# ---- L8 Lv3 O4 F4 도우미: 패드–손가락 최저점 높이 차 표·여유·처짐 목표 ----
check('L8 φ .9 높이 차 .01675(O2 finger_floor 표)', abs(LP.finger_offset(.9) - .01675) < 1e-9)
check('L8 표 사이 보간(.905 = .9·.91 가운데)', abs(LP.finger_offset(.905) - (.01675 + .01672) / 2) < 1e-9)
check('L8 표 밖 φ(.49·1.17) → None(판정 불가)', LP.finger_offset(.49) is None and LP.finger_offset(1.17) is None)
check('L8 누운 콜라 명목 여유 = .02625 − .01675', abs(LP.finger_clearance(.02625, .9) - .0095) < 1e-9)
check('L8 φ 표 밖이면 여유 None', LP.finger_clearance(.05, 1.3) is None)
tg, e = LP.sag_target((.29, 0., -.075), (.29, 0., -.045), (.281, .001, -.0595))
check('L8 처짐 목표: 실제가 1.45 cm 낮고 .9 cm 짧으면 그만큼 높이고 앞으로', abs(tg[2] - (-.075 + .0145)) < 1e-9 and abs(tg[0] - .299) < 1e-9
      and abs(tg[1] + .001) < 1e-9, (tg, e))

print(f'{"ALL PASS" if not FAILS else "FAILS " + str(len(FAILS))}')
sys.exit(1 if FAILS else 0)
