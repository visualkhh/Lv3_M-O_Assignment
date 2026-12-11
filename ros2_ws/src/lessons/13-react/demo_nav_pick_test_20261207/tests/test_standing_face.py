"""STANDING-FACE-01 가짜 시험 — pi/standing_face.py(깊이 렌더 + 가짜 ctx, 로봇·ROS 0). 실행: python3 이 파일."""
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'pi'))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.abspath(os.path.join(HERE, '..', '..')))   # lessons/13-react: orbit_auto_roi(바닥 맞춤)
import standing_face as SF  # noqa: E402
import orbit_auto_roi as OAR  # noqa: E402
from standing_render import cam_from_base, frames_at  # noqa: E402

FAILS = []


def check(name, cond, info=''):
    print(('PASS ' if cond else 'FAIL ') + name + ('' if cond else f'  {info}'))
    if not cond:
        FAILS.append(name)


ITEM = (1.0, 0.0)
SB = .55                                     # 시험의 차체 중심 → 물품 중심 거리
COKE = ('vcyl', ITEM, .02625, .133)
POKE = ('vcyl', ITEM, .0115, .170)           # 뚜껑 23 mm만 본뜬 가는 원통(폭 판정 표 경로 확인용)
CHOCO = lambda deg: ('box', ITEM, deg, .050, .037, .118)  # noqa: E731  축 0° = 긴 변(.050)이 x축 → x축에서 보면 얇은 면(.037)
CRUSH = lambda deg: ('box', ITEM, deg, .070, .036, .081)  # noqa: E731  H빔처럼 눌린 캔 근사(넓은 쪽 .070)
WIDE45 = ('box', ITEM, 45., .055, .040, .118)   # 대각선에서 외곽 .0672 > .060, 면은 .055·.040
TABLE = dict(coke250=.0525, pokeball_soda220_label=.023, chocoemong190_choco=.037)


def meas_from(base_xy, shape, n=4):
    hd = math.atan2(ITEM[1] - base_xy[1], ITEM[0] - base_xy[0])
    return SF.measure_frames(frames_at(cam_from_base(base_xy, hd), ITEM, shape, n=n), ITEM, base_xy, OAR.fit_floor)


B0 = (ITEM[0] - SB, ITEM[1])

# ---- S1 재기: 세운 콜라·초코(면 방향별) ----
m, why = meas_from(B0, COKE)
check('S1 콜라 잰 값 있음', m is not None, why)
check('S1 콜라 옆 폭 ≈ .0525(±.005)', m is not None and m['W_A'] is not None and abs(m['W_A'] - .0525) < .005, m and m['W_A'])
check('S1 콜라 높이 ≈ .133(±.006)', m is not None and abs(m['H'] - .133) < .006, m and m['H'])
check('S1 콜라 가운데 ±1.5 cm', m is not None and math.dist(m['centre_rect'], ITEM) < .015, m and m['centre_rect'])
w0 = meas_from(B0, CHOCO(0.))[0]
w90 = meas_from(B0, CHOCO(90.))[0]
w37 = meas_from(B0, CHOCO(36.5))[0]
check('S1 초코 얇은 면 보임 ≈ .037(±.005)', w0 and w0['W_A'] and abs(w0['W_A'] - .037) < .005, w0 and w0['W_A'])
check('S1 초코 넓은 면 보임 ≈ .050(±.005)', w90 and w90['W_A'] and abs(w90['W_A'] - .050) < .005, w90 and w90['W_A'])
check('S1 초코 대각선(36.5°, 외곽 .0622): 잰 폭 .055~.0625(띠 2~98 % 재기라 외곽보다 작게 나올 수 있음 — 기록)',
      w37 and w37['W_A'] and .055 <= w37['W_A'] <= .0625, w37 and w37['W_A'])
print('   참고: 초코 대각선 잰 폭', w37 and w37['W_A'])
check('S1 높이 띠는 기록만(h_A ≤ 꼭대기 −.012)', w90 and w90['h_A'] is not None and w90['h_A'] <= w90['H'] - .012 + 1e-6, w90)

# ---- S2 Q1 (b) 잡음 판정 폭 ----
check('S2 콜라 .0545 → 표 .0525', SF.grip_width(.0545, .0525) == (.0525, 'table'))
check('S2 포켓볼 .028 → 표 .023(차 3 mm)', SF.grip_width(.028, .023) == (.023, 'table'))
check('S2 초코 넓은 면 .052 → 잰 폭 .050', SF.grip_width(.052, .037) == (.050, 'measured'))
check('S2 찌그러진 캔 좁은 쪽 .035 → 잰 폭 .033', SF.grip_width(.035, .0525) == (.033, 'measured'))
check('S2 표 ±6 mm 경계(.0565−.002=.0545 vs 표 .0485) → 표', SF.grip_width(.0565, .0485)[1] == 'table')
check('S2 표 없음 → 잰 폭', SF.grip_width(.045, None) == (.043, 'measured'))

# ---- S3 판단 ----
st = SF.next_step('first', dict(H=.133, W_A=.0545), .30, .0525)
check('S3 폭 맞음 → grasp·표 폭', st['action'] == 'grasp' and st['grip_w'] == .0525 and st['grip_src'] == 'table', st)
check('S3 첫 자리 넓음 → move', SF.next_step('first', dict(H=.118, W_A=.062), .30, .037)['action'] == 'move')
check('S3 옮긴 자리 넓음 → next', SF.next_step('spot', dict(H=.118, W_A=.062), .30, .037)['action'] == 'next')
check('S3 폭 못 잼(None) 첫 자리 → move', SF.next_step('first', dict(H=.081, W_A=None), .30, .0525)['action'] == 'move')
check('S3 낮음(H .025 < H_SIDE .0325) → skip', SF.next_step('first', dict(H=.025, W_A=.040), .30, .0525)['action'] == 'skip')
check('S3 점 모자람 첫 자리 → skip, 옮긴 자리 → next',
      SF.next_step('first', None, .30, .0525)['action'] == 'skip' and SF.next_step('spot', None, .30, .0525)['action'] == 'next')
check('S3 H_SIDE x .30 → .0325, .36 → .105, .37 → None', SF.h_side(.30) == .0325 and SF.h_side(.36) == .105 and SF.h_side(.37) is None)
check('S3 W_MAX .060 그대로(O1 Q2)', SF.W_MAX == .060)

# ---- S4 둘레 자리 ----
sp = SF.spots_around(ITEM, B0, SB)
check('S4 네 자리 순서 +45 −45 +90 −90', [s[3] for s in sp] == [45., -45., 90., -90.], sp)
check('S4 모두 같은 거리', all(abs(math.dist(s[:2], ITEM) - SB) < 1e-9 for s in sp))
check('S4 heading이 물품을 봄', all(abs(math.remainder(math.atan2(ITEM[1] - s[1], ITEM[0] - s[0]) - s[2], 2 * math.pi)) < 1e-9 for s in sp))
check('S4 +45 = 물품 둘레 반시계(차체가 −x쪽이면 y −)', sp[0][1] < 0 and sp[1][1] > 0, sp[:2])


# ---- S5 흐름(가짜 ctx) ----
class Ctx:
    def __init__(self, shape, table_w, fail_spots=(), base=B0):
        self.shape, self.table_w, self.fail = shape, table_w, set(fail_spots)
        self.item, self.x_grasp, self.standoff_base, self.fit_floor = 'x', .30, SB, OAR.fit_floor
        self.base = base
        self.hd = math.atan2(ITEM[1] - base[1], ITEM[0] - base[0])
        self.went, self.photos, self.logs = [], [], []

    def pose(self):
        return (self.base[0], self.base[1], self.hd)

    def frames(self):
        return frames_at(cam_from_base(self.base, self.hd), ITEM, self.shape)

    def go_spot(self, sp):
        k = len(self.went)
        self.went.append(sp)
        if k in self.fail:
            return False, '본 바닥 길 없음(가짜)'
        self.base, self.hd = (sp[0], sp[1]), sp[2]
        return True, dict(len=0.3)

    def look(self, centre):
        return self.frames(), True, 'ok'

    def log(self, msg):
        self.logs.append(msg)

    def photo(self, tag, extra=None):
        self.photos.append(tag)


c = Ctx(COKE, .0525)
o = SF.run_flow(c, ITEM)
check('S5 콜라: 바로 잡음·표 폭·안 옮김', o['code'] is None and o['grip_src'] == 'table' and o['grip_w'] == .0525 and not c.went, o['why'])

c = Ctx(CHOCO(90.), .037)
o = SF.run_flow(c, ITEM)
check('S5 초코 넓은 면: 바로 잡음·잰 폭(≈.048~.053)', o['code'] is None and o['grip_src'] == 'measured' and .045 < o['grip_w'] < .055 and not c.went, o)

c = Ctx(WIDE45, .037)
o = SF.run_flow(c, ITEM)
check('S5 대각선이 넓은 상자: +45° 자리로 옮겨 잡음', o['code'] is None and o['moved_deg'] == 45. and len(c.went) == 1, o['why'])
check('S5 사진 standwide → standspot', c.photos[:2] == ['standwide', 'standspot'], c.photos)
check('S5 옮긴 뒤 t가 물품 중심 ±1.5 cm', o['code'] is None and math.dist(o['t'], ITEM) < .015, o.get('t'))

c = Ctx(CRUSH(90.), .0525, fail_spots=(0, 1))   # 45° 상자는 ±90°도 대각선이라, ±90°에서 좁은 면이 보이는 눌린 캔으로 봄
o = SF.run_flow(c, ITEM)
check('S5 ±45° 길 없음 → +90° 자리에서 잡음', o['code'] is None and o['moved_deg'] == 90. and len(c.went) == 3, o['why'])
c = Ctx(WIDE45, .037, fail_spots=(0, 1))
o = SF.run_flow(c, ITEM)
check('S5 45° 상자 ±45° 길 없음 → ±90°도 대각선 → 14', o['code'] == 14 and len(c.went) == 4, o['why'])

c = Ctx(WIDE45, .037, fail_spots=(0, 1, 2, 3))
o = SF.run_flow(c, ITEM)
check('S5 네 자리 모두 길 없음 → 14·klass 없음', o['code'] == 14 and o['rec']['klass'] is None and len(c.went) == 4, o['why'])

c = Ctx(('box', ITEM, 45., .085, .085, .10), None)
o = SF.run_flow(c, ITEM)
check('S5 어느 쪽도 > .0725 → 14·C 기록', o['code'] == 14 and o['rec']['klass'] == 'C' and len(c.went) == 4, (o['why'], o['rec']['klass']))

c = Ctx(('box', ITEM, 0., .05, .05, .025), .0525)
o = SF.run_flow(c, ITEM)
check('S5 낮은 물품(H .025) → 14·안 옮김', o['code'] == 14 and not c.went, o['why'])

c = Ctx(CRUSH(90.), .0525)
o = SF.run_flow(c, ITEM)
check('S5 눌린 캔 넓은 쪽(.070) → 옮겨서 좁은 쪽으로 잡음·잰 폭',
      o['code'] is None and o['moved_deg'] in (45., -45., 90., -90.) and o['grip_src'] == 'measured' and o['grip_w'] < .058, o)

c = Ctx(POKE, .023)
o = SF.run_flow(c, ITEM)
check('S5 포켓볼(가는 원통 23 mm): 표 폭 그대로', o['code'] is None and o['grip_src'] == 'table' and o['grip_w'] == .023, o)

# ---- S6 카메라가 차체 중심선 왼쪽 .0325(실물 D435): 닫는 방향 기준은 차체 중심 ----
hd = 0.
cam = cam_from_base(B0, 0., left=.0325)
mm, _ = SF.measure_frames(frames_at(cam, ITEM, CHOCO(0.)), ITEM, B0, OAR.fit_floor)
check('S6 카메라 왼쪽 치우침에도 얇은 면 ≈ .037(±.006)', mm and mm['W_A'] and abs(mm['W_A'] - .037) < .006, mm and mm['W_A'])

print('결과:', 'ALL PASS' if not FAILS else f'FAIL {len(FAILS)}: {FAILS}')
sys.exit(1 if FAILS else 0)
