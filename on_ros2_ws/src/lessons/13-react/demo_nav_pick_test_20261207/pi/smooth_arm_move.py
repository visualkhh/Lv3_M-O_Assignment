#!/usr/bin/env python3
"""[시연 초안, 12-08] 팔 부드러운 펴기 — OpenCR 직접(bringup·launch 꺼진 상태에서만). 실물 미검증, Lv3 검토 대상.

목표: front(정면, 과제용) = [0, -.27303, 1.10982, -.80752]  ← 촬영 자세 B와 같은 팔 모양, j1만 정면(0)
      capture(촬영 B 왼쪽) = [1.333, -.27303, 1.10982, -.80752]
관절 순서는 v13m 펴기와 같다: (j3가 80°보다 많이 접혀 있으면 j3→80°) → j4 → j3 → j2 → j1.
v13m과 다른 점(멈칫 제거):
  - 관절마다 목표를 한 번만 보내고, 서보 자체 속도 프로파일(--vel/--acc, 속도 기반 모드)로 가속·감속한다.
  - 앞 관절이 75% 가면(또는 40 tick 남으면) 다음 관절을 바로 시작한다(도착·정착 대기 없음).
  - 55 tick 경유점·4 tick 처짐 보상·dwell 없음. 끝에 처짐이 8 tick 넘게 남은 관절만 한 번 보정(≤30 tick).
감시(위반 시 그 자리 hold = 현재 위치를 목표로, 토크 유지, 종료 2):
  전류 > --current-limit-ma(기본 900), 움직일 관절이 1.5 s 동안 2 tick 미만 변화(목표까지 30 tick 넘게 남음),
  예상 속도의 2.5배 초과(시간 기반 모드 대비), 통신 오류(쓰기 중단), Ctrl+C.
쓰지 않는 것: 토크(149/199), 바퀴(150-170), 그리퍼 커밋(221). 영수증·state 잠금은 쓰지 않는다(사용자 12-08 시연 지시).
현재 위치가 이미 목표면 아무 관절도 움직이지 않고 끝난다. B ↔ 정면 전환도 같은 도구(j1만 움직임).
Lv3 DEMO-FRONT-SMOOTH-01 조건(12-08):
  S1 끝 오차: 보정 뒤 모든 관절 |목표−현재| ≤ 12 tick이 아니면 hold·stopped·종료 2.
  S2 Drive Mode: ~/p3_demo_search/drive_mode_evidence.json(v13m 실물 breakaway 표)에서 관절 4개 모두 velocity_based여야 커밋.
  S3 배터리 전압: (12-08 사용자 결정) 사람 입력 없앰. 대신 OpenCR 제어표 42(int32, 0.01 V, 읽기만)를 읽는다.
     시작: 값이 3S 범위 9.0~13.0 V 밖(읽기 불가 포함)이거나 < 12.0 V면 refused(쓰기 0, 잠금 없음) — Lv3 12-08 fail-closed.
     이동 중 0.5 s마다 읽어 < 11.5 V면 hold. 이동 중 범위 밖 값은 기록하고 계속.
  12-08 실물 1회째 수정: 순차에서 관절이 처짐으로 13~30 tick 모자라게 멈추면(0.3 s 정체) 그 관절 목표에
     모자란 만큼(≤30 tick) 더 주고 바로 다음 관절로 간다(전에는 ≤12를 끝없이 기다리다 42 s 뒤 시간 초과).
     단계별 시간 제한 = 사다리꼴 시간×3+6 s.
  12-08 실물 2회째 수정(j3 깊은 접힘에서 목표를 168 tick 앞에 한 번에 줘서 서보 내부 목표만 앞서 가고 관절이 못 따라가
     위치 오차→전류 1323 mA hold): 목표를 현재 위치에서 최대 --lead(기본 60) tick 앞에만 두고, 관절이 움직이는 대로
     10 tick 이상 앞당길 때마다 다시 커밋(경유점 정지 없음). 그 관절 전류가 --soft-ma(기본 700) 넘으면 앞당기지 않음.
     고착 판정은 3.0 s(v13m 깊은 접힘에서 3 s 단위로 풀린 기록).
  12-08 실물 3회째(reached, 멈칫): OpenCR 거래 1회 ≈ 26 ms(v13m writes 기록 중앙값), 커밋 1회 = 19 거래 ≈ 501 ms라
     60 tick 앞 목표를 0.3 s에 다 가고 다음 커밋까지 섰다. 고침:
     - 이어 커밋(앞당김)은 바뀐 관절 1개만: goal 쓰기 1 + heartbeat 1(값은 기억, 읽기 생략) + 연결 확인 1 + 220 1
       + 그 관절만 sentinel·222·읽기 3(앞당김 2번에 1번; 단계 시작·최종·처짐 보정은 늘 그 관절 확인; 첫 커밋·끝 보정·hold는 5관절 전부 쓰고 전부 확인) → 4~7 거래.
     - 감시 읽기는 present 4관절(224~239 16 바이트)·전류 4관절(264~271 8 바이트)을 한 번에(각 1 거래, 읽기만).
       시작 때 한 번에 읽은 값과 하나씩 읽은 값이 같을 때만 쓰고, 다르거나 실패하면 예전처럼 하나씩 읽음.
  S4 stopped는 보고서에 기록만 한다. 잠금 파일은 만들지 않는다(12-10 밤 사용자 "쓸데없는 조건이나 제약 만들지말라고" → Lv3 승인으로 SMOOTH_STOPPED.lock 제거).
  다음 실행은 시작 자세·전류 검사와 실행 중 감시로 지킨다. 예전 잠금 파일이 남아 있어도 무시한다.
     수동 대체는 보관본 unfold_only_v13m.sh만.
  첫 실물 vel 12·acc 4. --mode overlap(75%)은 F 경로 FCL 통과 때만, 아니면 sequential(앞 관절 ≤12 tick 도착 즉시 다음, dwell 0).
12-10 Lv3 FOLD-A7 ② --to fold_stop(코드·가짜 시험 범위만 승인, Pi 설치·실물은 별도 요청 — 그 전에는 접기 금지 그대로):
  정면·B ±33 tick(≈.05 rad)에서만, 펴기 단계 역순으로 한 관절씩(sequential만, 앞 관절이 멈춘 뒤 다음).
  목표 S′ = 멈출 지점 S(FOLD_STOP, 결과 5e7794f0)에서 마지막 단계 관절(j2·j3)만 출발 쪽으로 12 tick 당긴 점(Lv3 12-10 (3),
  FCL artifacts/urdf20261210_fold_stop_pull_v1: 원래 경로 위, S′+12=S ≥14.0 mm, S′+24 ≥11.8 mm).
  접힘 기준은 이번 부팅의 가장 최근 reached smooth 펴기 보고서 시작 자세와 맞는 기록(select_fold_ref, 보고서 SHA 기록) — 없으면 거부.
  S′를 넘는 목표 0(처짐 보상·끝 보정 없음, 모자람 ≤30 tick 허용, 넘침 >12 tick이면 hold). 끝나면 토크 유지, 이어서 접는 명령 없음.
  그 뒤: 받치기 → 정상 종료·전원 OFF → 남은 만큼(당긴 12 tick 포함) 손으로 접기.
"""
import argparse, hashlib, json, math, os, shutil, sys, time
from pathlib import Path

V13M = Path.home() / 'p3_capture_release_v13m'
sys.path.insert(0, str(V13M))

SHAPE = [-0.27303, 1.10982, -0.80752]                      # 촬영 B의 j2~j4 (FCL·전류 실측 있는 모양)
TARGETS = {'front': [0.0] + SHAPE, 'capture': [1.333] + SHAPE}
PRE_Q3_DEG = 80.0
TICK = 4096 / (2 * math.pi)
MA_PER_UNIT = 2.69
TICKS_PER_S_PER_VEL = 0.229 * 4096 / 60                     # 속도 기반: vel 1 = 0.229 rpm


# ---- 12-10 Lv3 FOLD-A7 ②: 멈출 지점(fold_stop)까지만 접기 ----
# 근거: artifacts/urdf20261210_fold_rev_fcl_v2_bracket/result.json 5e7794f0 (공칭 모형 + Pi 브래킷 보수 상자, 라이다 75/83/91 모두
# 멈출 지점까지 ≥10 mm, 최소 13.7 mm, 브래킷 78.8 mm). 접기 = 펴기 단계 역순, 한 관절씩. 멈출 지점 뒤(접촉 구간)는 명령하지 않는다.
FOLD_RESULT_SHA256 = '5e7794f011d4f9a93f58d136a201f4aca78dd7aa4d2802151d1205a9ec965444'
FOLD_NOMINAL_START = {   # 계산에 쓴 출발 자세 tick(같은 offsets로 to_tick(TARGETS)와 같아야 함 — 다르면 거부)
    'front': [2541, 1886, 3178, 1540],
    'capture': [3410, 1886, 3178, 1540],
}
FOLD_REFS = {   # 기록된 접힘 자세(tick, j1~j4)
    'fold_0812': [2969, 966, 3361, 1553],
    'fold_0EQ': [3501, 945, 3557, 2374],
    'fold_1208': [3411, 709, 3497, 2553],
    'fold_1209': [2716, 690, 3532, 2513],
}
FOLD_STOP = {   # (출발, 접힘 자세) → 멈출 지점 tick(모든 쌍 ≥10 mm인 마지막 표본)
    ('capture', 'fold_0812'): [2969, 966, 3284, 1540],
    ('capture', 'fold_0EQ'): [3501, 945, 3284, 1540],
    ('capture', 'fold_1208'): [3410, 818, 3178, 1540],
    ('capture', 'fold_1209'): [2716, 817, 3178, 1540],
    ('front', 'fold_0812'): [2969, 966, 3284, 1540],
    ('front', 'fold_0EQ'): [3501, 945, 3286, 1540],
    ('front', 'fold_1208'): [3411, 817, 3178, 1540],
    ('front', 'fold_1209'): [2716, 818, 3178, 1540],
}
FOLD_START_TOL = 33        # 출발 자세 허용(tick) ≈ .05 rad(Lv3: 정면·B ±.05에서만)
FOLD_PULL = 12             # Lv3 (3): 마지막(잘린) 단계 관절(j2·j3, 처짐이 접는 쪽)의 S를 출발 쪽으로 12 tick 당긴 S′가 목표.
                           # S′+12 넘침 hold = S(≥13.7 mm), S′+24 = S+12(≥11.8 mm). 당긴 만큼은 사람이 손으로 더 접는다.
FOLD_PULL_JOINTS = (1, 2)  # 0-based j2·j3. 마지막 단계가 다른 관절이면 거부(8경로 모두 j2 또는 j3)
FOLD_MATCH_TICKS = 100     # 이번 부팅 펴기 시작 자세 ↔ 기록 접힘 자세(관절마다). 기록끼리 가장 가까운 쌍(0EQ·1208)도 j2 236 tick 차이


def to_tick(q, off):
    return int(round((q + off) * TICK + 2048))


def to_logical(t, off):
    return (t - 2048) / TICK - off


def phases_from(present, target, off):
    """[(관절 번호, 목표 tick)] — v13m 순서, 3 tick 이하 차이는 건너뜀."""
    out = []
    pre = to_tick(math.radians(PRE_Q3_DEG), off[2])
    if present[2] > pre and target[2] < pre:
        out.append((2, pre))
    for j in (3, 2, 1, 0):
        out.append((j, target[j]))
    cur = list(present[:4]); res = []
    for j, t in out:
        if abs(t - cur[j]) > 3:
            res.append((j, t)); cur[j] = t
    return res


def fold_phases(present, folded, off):
    """펴기 단계(folded → present)를 거꾸로: [(관절, 목표 tick)]. urdf20261210_fold_rev_fcl.fold_phases와 같은 계산."""
    unf = phases_from(list(folded[:4]) + [0], list(present[:4]), off)
    cur = list(folded[:4]); before = []
    for j, t in unf:
        before.append((j, cur[j])); cur[j] = t
    return list(reversed(before))


def fold_stop_plan(present, ref, off):
    """-> (단계, 끝 목표 S′, 출발 이름, S). 쓰기 전에 부름. 아래면 Refused(쓰기 0):
    offsets가 계산 때와 다름 / 출발이 정면·B ±FOLD_START_TOL이 아님 / 접힘 기준 없음 / 멈출 지점이 이 역순 경로 위에 없음 /
    마지막 단계 관절이 j2·j3이 아님.
    단계 = 계산 때 출발 자세에서의 역순 접기를 멈출 지점 S에서 자르고, 마지막 단계만 출발 쪽으로 FOLD_PULL 당긴 것(S′, 원래 경로 위).
    끝 목표에서 움직이지 않는 관절은 지금 위치."""
    for kind, q in TARGETS.items():
        if [to_tick(v, o) for v, o in zip(q, off)] != FOLD_NOMINAL_START[kind]:
            raise Refused(f'offsets가 접기 계산 때와 다름({kind}: {[to_tick(v, o) for v, o in zip(q, off)]} ≠ {FOLD_NOMINAL_START[kind]})')
    if ref not in FOLD_REFS:
        raise Refused(f'접힘 기준 {ref} 없음')
    dev, kind = min((max(abs(a - b) for a, b in zip(present[:4], FOLD_NOMINAL_START[k])), k) for k in ('front', 'capture'))
    if dev > FOLD_START_TOL:
        raise Refused(f'fold_stop은 정면·B ±{FOLD_START_TOL} tick(≈.05 rad)에서만 시작: 지금 {list(present[:4])}, 가장 가까운 {kind}에서 {dev} tick')
    stop = FOLD_STOP[(kind, ref)]
    cur = list(FOLD_NOMINAL_START[kind]); out = []; hit = False
    for j, t in fold_phases(FOLD_NOMINAL_START[kind], FOLD_REFS[ref], off):
        lo, hi = sorted((cur[j], t))
        if all(abs(cur[i] - stop[i]) <= 3 for i in range(4) if i != j) and lo - 3 <= stop[j] <= hi + 3:
            if abs(stop[j] - cur[j]) > 3:
                out.append((j, stop[j]))
            cur[j] = stop[j]; hit = True
            break
        if abs(t - cur[j]) > 3:
            out.append((j, t))
        cur[j] = t
    if not hit or max(abs(a - b) for a, b in zip(cur, stop)) > 3 or not out:
        raise Refused(f'멈출 지점 {stop}이 {kind}→{ref} 역순 경로 위에 없음(끝 {cur})')
    out = pull_last(FOLD_NOMINAL_START[kind], out)          # S → S′
    end = [int(present[i]) for i in range(4)]
    for j, t in out:
        end[j] = t
    return out, end, kind, list(stop)


def pull_last(start, phases):
    """마지막 단계 (j, S_j)를 그 단계 출발값 쪽으로 FOLD_PULL 당김(그 단계 출발값을 넘지 않음, 남는 움직임 ≤3이면 그 단계 없앰).
    -> 새 단계 목록. 마지막 관절이 FOLD_PULL_JOINTS 밖이면 Refused."""
    j, t = phases[-1]
    if j not in FOLD_PULL_JOINTS:
        raise Refused(f'마지막 단계 관절 joint{j + 1}은 당길 대상(j2·j3)이 아님')
    frm = start[j]
    for jj, tt in phases[:-1]:
        if jj == j:
            frm = tt
    d = 1 if t > frm else -1
    nt = t - d * FOLD_PULL
    if (nt - frm) * d <= 3:
        return list(phases[:-1])
    return list(phases[:-1]) + [(j, nt)]


class Hold(Exception):
    pass


class Refused(Exception):
    """아무 것도 쓰기 전 거부(배터리 낮음 등) — 잠금 만들지 않음."""


class Arm:
    def __init__(self, bus, RCM, log):
        self.bus, self.R, self.log = bus, RCM, log
        self.gripper_goal = None
        self.commit_s = []

    def voltage(self):
        """OpenCR 배터리 전압(V), 읽기만. 범위 밖이면 None."""
        v = self.bus.read(BATTERY_ADDR, 4) * 0.01
        return round(v, 2) if V_PLAUSIBLE[0] <= v <= V_PLAUSIBLE[1] else None

    def present(self):
        return [self.bus.read(a, 4) for a in self.R.PRESENT]

    # --- 12-08: 거래 수 줄이기 -------------------------------------------------------------------
    def _block(self, a, n, width):
        """연속 주소 a..a+n-1 한 번에 읽기(읽기만). 실패면 Bus와 같이 dead 처리."""
        b = self.bus
        if b.dead:
            raise self.R.CommFault('bus closed after communication fault')
        data, comm, err = b.packet.readTxRx(b.port, self.R.ID, a, n)
        if comm != 0 or err != 0 or not isinstance(data, (list, tuple)) or len(data) != n:
            b.dead = True
            raise self.R.CommFault(f'BLOCK READ {a}/{n} comm={comm} err={err}')
        raw = bytes(data)
        return [int.from_bytes(raw[i:i + width], 'little', signed=True) for i in range(0, n, width)]

    def probe_block(self):
        """정지 상태에서 한 번에 읽기 = 하나씩 읽기인지 확인 → 맞으면 이후 감시는 한 번에 읽기."""
        R = self.R
        self.block = False
        if list(R.PRESENT[:4]) != [224, 228, 232, 236] or list(R.CURRENT[:4]) != [264, 266, 268, 270]:
            return 'address map differs'
        one = [self.bus.read(a, 4) for a in R.PRESENT[:4]]
        try:
            blk = self._block(224, 16, 4)
            cur = self._block(264, 8, 2)
        except Exception as e:  # noqa: BLE001 — 시험 읽기 실패만 되돌리고 하나씩 읽기로
            self.bus.dead = False
            return f'block read failed: {e!r}'
        if max(abs(x - y) for x, y in zip(one, blk)) > 2 or len(cur) != 4:
            return f'block present {blk} != single {one}'
        self.block = True
        return 'ok'

    def state(self):
        """(present 4, current 4 원시값)."""
        if getattr(self, 'block', False):
            return self._block(224, 16, 4), self._block(264, 8, 2)
        return self.present()[:4], self.currents()

    def commit_joint(self, goal, j, verify):
        """관절 j 목표만 바꿔 커밋(메일박스의 다른 관절은 직전 222 읽기/커밋 값 그대로)."""
        R = self.R; t_c = time.monotonic()
        try:
            self.bus.write(R.GOAL[j], 4, int(goal[j]))
            self.hb = (self.hb + 1) % 256
            self.bus.write(19, 1, self.hb)
            t0 = time.monotonic()
            while self.bus.read(15, 1) != 1:
                if time.monotonic() - t0 > .2:
                    raise R.Fault('heartbeat window did not open')
                time.sleep(.005)
            self.bus.write(220, 1, 1); self.in_window(t0)
            if verify:
                self.bus.write(R.GOAL[j], 4, R.SENTINEL[j]); self.bus.write(222, 1, 1)
                g = self.bus.read(R.GOAL[j], 4)
                if g == R.SENTINEL[j] or g != int(goal[j]):
                    raise R.Fault(f'joint{j + 1} goal commit not reflected: wanted {goal[j]} got {g}')
        finally:
            self.commit_s.append(time.monotonic() - t_c)

    def currents(self):
        return [self.bus.read(a, 2) for a in self.R.CURRENT]

    def read_goals(self):
        R = self.R
        for a, s in zip(R.GOAL, R.SENTINEL):
            self.bus.write(a, 4, s)
        self.bus.write(222, 1, 1)
        g = [self.bus.read(a, 4) for a in R.GOAL]
        if any(x == s for x, s in zip(g, R.SENTINEL)) or any(not 0 <= x <= 4095 for x in g):
            raise R.Fault('goal read-back not fresh / out of range: ' + str(g))
        return g

    def window(self):
        hb = self.bus.read(19, 1)
        self.hb = (hb + 1) % 256
        self.bus.write(19, 1, self.hb)
        t0 = time.monotonic()
        while time.monotonic() - t0 < .2:
            if self.bus.read(15, 1) == 1:
                return t0
            time.sleep(.005)
        raise self.R.Fault('heartbeat window did not open')

    def in_window(self, t0):
        if time.monotonic() - t0 > self.R.WINDOW_S:
            raise self.R.Fault('heartbeat window expired before trigger')

    def set_profiles(self, vel, acc):
        R = self.R
        for a in R.ACC:
            self.bus.write(a, 4, acc)
        for a in R.VEL:
            self.bus.write(a, 4, vel)
        t0 = self.window(); self.bus.write(304, 1, 1); self.bus.write(328, 1, 1); self.in_window(t0)
        for a in R.ACC + R.VEL:
            self.bus.write(a, 4, R.PROFILE_SENTINEL)
        self.bus.write(306, 1, 1); self.bus.write(330, 1, 1)
        got_a = [self.bus.read(a, 4) for a in R.ACC]; got_v = [self.bus.read(a, 4) for a in R.VEL]
        if got_a != [acc] * 4 or got_v != [vel] * 4:
            raise R.Fault(f'profile not applied acc={got_a} vel={got_v}')

    def commit(self, goal, verify=True):
        t_c = time.monotonic()
        try:
            self._commit(goal, verify)
        finally:
            self.commit_s.append(time.monotonic() - t_c)

    def _commit(self, goal, verify=True):
        for a, v in zip(self.R.GOAL[:4], goal):
            self.bus.write(a, 4, int(v))
        t0 = self.window(); self.bus.write(220, 1, 1); self.in_window(t0)
        if verify:
            g = self.read_goals()
            if g[:4] != [int(v) for v in goal]:
                raise self.R.Fault(f'goal commit not reflected: wanted {goal} got {g[:4]}')
            if self.gripper_goal is not None and abs(g[4] - self.gripper_goal) > 3:
                raise self.R.Fault('gripper goal changed unexpectedly')


DEMO = Path.home() / 'p3_demo_search'
STOP_LOCK = DEMO / 'reports' / 'SMOOTH_STOPPED.lock'   # 12-10 밤부터 만들지도 읽지도 않음(옛 파일 이름 기록용)
END_TOL = 12
SAG_MAX = 30                 # 처짐으로 볼 최대 모자람(그 이상 정체는 고착 hold)
SETTLE_S = .3                # 이 시간 동안 2 tick 미만 변화면 '멈춤'
STALL_S = 3.0                # 목표까지 30 tick 넘게 남았는데 이 시간 동안 2 tick 미만 변화 → 고착 hold
SOFT_CUM_S = 8.0             # 한 관절이 soft 전류를 넘은 누적 시간 상한(Lv3 C2) → hold
MIN_FREE_MB = 500            # 시작 때 디스크 여유(Lv3 C2) 미만이면 refused
ROLL_STEP = 10               # 앞선 목표를 이만큼 이상 앞당길 때만 다시 커밋
V_MIN_START, V_MIN_RUN = 12.0, 11.5
BATTERY_CHECK = True          # 12-10 밤 사용자 "unfold only 배터리 조건 없애": --no-battery-check면 False(전압은 읽어 기록만)
V_PLAUSIBLE = (9.0, 13.0)    # 3S 배터리(Lv3 12-08)
BATTERY_ADDR = 42            # OpenCR 제어표 battery_voltage {42,4}, 0.01 V (opencr_control_table.hpp)
ACC_TICKS_PER_S2 = 214.577 * 4096 / 3600.0


def write_synced(path, text):
    """쓰고 flush·fsync, 폴더도 fsync(12-08 1회째 보고서가 재부팅으로 0 바이트가 된 일 방지, Lv3 C2)."""
    with open(path, 'w', encoding='utf-8') as f:
        f.write(text); f.flush(); os.fsync(f.fileno())
    fd = os.open(str(Path(path).parent), os.O_RDONLY)
    try:
        os.fsync(fd)
    finally:
        os.close(fd)


def drive_mode_ok():
    p = DEMO / 'drive_mode_evidence.json'
    try:
        d = json.loads(p.read_text())
    except Exception as e:  # noqa: BLE001
        return False, f'근거 파일 없음/읽기 실패 {p}: {e!r}'
    bad = [j for j in '1234' if not (d.get('joints', {}).get(j) or {}).get('velocity_based')]
    return (not bad), (f'관절 {bad} 속도 기반 근거 없음' if bad else 'joints 1-4 velocity_based')


GRIP_ADDR_PRESENT, GRIP_GOAL_ADDR, GRIP_COMMIT_ADDR = 240, 216, 221   # opencr_control_table.hpp (gripper present/goal/write)


def grip_m(tick):
    """그리퍼 tick → URDF 관절값(m): rad(tick) × −0.015 (opencr_definitions RAD_TO_METER)."""
    return (tick - 2048) * 2 * math.pi / 4096 * -0.015


def grip_tick(m):
    return int(round(2048 - m / 0.015 * 4096 / (2 * math.pi)))


GRIP_LAUNCH_MAX = 0.0185     # URDF 상한 .019 — 이보다 열려 있으면 launch 활성화가 거부됨(12-08 14:47 실물)
GRIP_SAFE_OPEN = 0.018     # 상한 .019보다 .001 안쪽(약 43 tick)
GRIP_LAUNCH_MIN = -0.0095    # URDF 하한 -.010 — 이보다 닫혀 있으면 launch 활성화가 거부됨(12-10 12:07 실물: 2483 tick = -.01001)
GRIP_SAFE_CLOSE = -0.009     # 하한보다 .001 안쪽(약 44 tick). 닫힘 끝 = 빈 그리퍼라 조금 여는 것뿐(잡은 물품 없음)


def grip_inside(arm, R, log, g):
    """12-08: 그리퍼가 열림 한계(.019) 끝이면 .018로 조금 닫아 둠(launch 켤 때 범위 검사 통과용).
    12-10: 닫힘 한계(-.010) 끝(빈 그리퍼를 끝까지 닫음)이면 -.009로 조금 엶 — 같은 이유(실물 12:07 활성화 거부).
    쓰는 것: 216(그리퍼 목표)·19/15(heartbeat 창)·221(그리퍼 커밋). 222 되읽기로 확인, 3 s 안에 present ±15 tick."""
    t_now = arm.bus.read(GRIP_ADDR_PRESENT, 4); m = grip_m(t_now)
    log('gripper', present_tick=t_now, present_m=round(m, 4))
    if GRIP_LAUNCH_MIN <= m <= GRIP_LAUNCH_MAX:
        return g
    side = 'open_end' if m > GRIP_LAUNCH_MAX else 'closed_end'
    want = grip_tick(GRIP_SAFE_OPEN if side == 'open_end' else GRIP_SAFE_CLOSE)
    arm.bus.write(GRIP_GOAL_ADDR, 4, want)
    t0 = arm.window(); arm.bus.write(GRIP_COMMIT_ADDR, 1, 1); arm.in_window(t0)
    g2 = arm.read_goals()
    if g2[4] != want or g2[:4] != g[:4]:
        raise R.Fault(f'gripper commit not reflected / arm goals changed: wanted g[4]={want} arm {g[:4]} got {g2}')
    t0 = time.monotonic()
    while time.monotonic() - t0 < 3.0:
        t_now = arm.bus.read(GRIP_ADDR_PRESENT, 4)
        if abs(t_now - want) <= 15:
            break
        time.sleep(.1)
    log('gripper_closed_to_safe' if side == 'open_end' else 'gripper_opened_to_safe', goal_tick=want, present_tick=t_now,
        present_m=round(grip_m(t_now), 4))
    if abs(t_now - want) > 15:
        raise R.Fault(f'gripper did not reach {want} (present {t_now})')
    arm.gripper_goal = want
    return g2


def run(arm, R, off, target_q, vel, acc, limit_ma, log, mode='sequential', lead=60, soft_ma=700., fold_ref=None):
    no_overshoot = fold_ref is not None      # fold_stop: 멈출 지점을 넘는 목표 0(처짐 보상·끝 보정으로 넘겨 주지 않음)
    if arm.bus.read(14, 1) != 0:
        raise R.Fault('firmware debug_mode on')
    if arm.bus.read(16, 1) != 1:
        raise R.Fault('manipulator not connected')
    if arm.bus.read(199, 1) != 1:
        raise R.Fault('arm torque not all ON')
    if arm.bus.read(15, 1) != 0:
        raise R.Fault('another heartbeat source is active (launch still running?)')
    raw_v = arm.bus.read(BATTERY_ADDR, 4); volt = arm.voltage()
    log('battery', volt=volt, raw=raw_v)
    if not BATTERY_CHECK:
        log('battery_check_off', volt=volt, raw=raw_v, note='시작 거부·이동 중 hold 없음, 기록만')
    elif volt is None:
        raise Refused(f'battery register {BATTERY_ADDR} raw={raw_v} ({raw_v * 0.01:.2f} V) outside {V_PLAUSIBLE} V → 읽기 불가, 움직이지 않음')
    elif volt < V_MIN_START:
        raise Refused(f'battery {volt} V < {V_MIN_START} V (OpenCR) → 충전 뒤 실행')
    p = arm.present()
    if no_overshoot:                          # fold_stop: 읽기만 한 지금 자세로 먼저 판단(거부면 쓰기 0, 목표 되읽기 sentinel도 안 씀)
        if mode != 'sequential':
            raise Refused('fold_stop은 sequential만')
        ph, target, fkind, stop_s = fold_stop_plan(p[:4], fold_ref, off)
        log('fold_stop_plan', ref=fold_ref, start_kind=fkind, stop_S=stop_s, target_S_prime=target, pull=FOLD_PULL,
            phases=[(j + 1, t) for j, t in ph], result_sha256=FOLD_RESULT_SHA256)
    g = arm.read_goals(); arm.gripper_goal = g[4]
    gap = [abs(a - b) for a, b in zip(g[:4], p[:4])]
    if max(gap) > 60:
        raise R.Fault(f'held goal far from present {gap} ticks; writing nothing')
    g = grip_inside(arm, R, log, g)
    if not no_overshoot:
        target = [to_tick(q, o) for q, o in zip(target_q, off)]
        ph = phases_from(p, target, off)
    p_start = list(p[:4])
    log('start', present=p[:4], held_goal=g[:4], target=target, phases=[(j + 1, t) for j, t in ph])
    if not ph:
        log('already_at_target'); return p
    arm.set_profiles(vel, acc)
    log('block_read', result=arm.probe_block())
    speed = vel * TICKS_PER_S_PER_VEL
    goal = list(g[:4])
    k = 0; started = {}
    total = sum(abs(t - p[j]) for j, t in ph)
    deadline = time.monotonic() + total / speed * 3.0 + 15.0
    a_t = acc * ACC_TICKS_PER_S2
    vmin = [None]; next_v = [0.0]

    def phase_time(d):
        d = abs(d)
        return 2 * math.sqrt(d / a_t) if d <= speed * speed / a_t else d / speed + speed / a_t

    def lead_goal(pos, t):
        d = t - pos
        return t if abs(d) <= lead else pos + (lead if d > 0 else -lead)

    rolls = [0]

    def start_phase(i, now_p):
        j, t = ph[i]
        goal[j] = lead_goal(now_p[j], t)
        if i == 0:
            arm.commit(goal)                        # 첫 커밋: 5관절 전부 쓰고 전부 확인
        else:
            arm.commit_joint(goal, j, verify=True)  # 이후 단계 시작: 그 관절만 쓰고 그 관절 확인(멈칫 줄임)
        now = time.monotonic()
        for q in started.values():          # 같은 관절의 앞 단계는 새 목표로 대체됨 → 감시에서 뺌
            if q['j'] == j:
                q['sup'] = True
        started[i] = dict(j=j, t=t, s=now_p[j], last=now_p[j], last_t=now, prev=(now_p[j], now),
                          lim=round(phase_time(t - now_p[j]) * 3 + 6.0, 1), final_sent=goal[j] == t, throttled=False)
        started[i]['until'] = now + started[i]['lim']
        log('phase', n=i + 1, joint=j + 1, frm=now_p[j], to=t, first_goal=goal[j])

    def roll(s, now_p, ma):
        """앞선 목표를 현재 위치 기준으로 앞당김(전류 soft 넘으면 보류)."""
        j = s['j']
        if abs(ma[j]) > soft_ma:
            if not s['throttled']:
                log('lead_throttled', joint=j + 1, present=now_p[j], goal=goal[j], current_ma=ma[:4])
            s['throttled'] = True
            return
        s['throttled'] = False
        new = lead_goal(now_p[j], s['t'])
        if (new - goal[j]) * (s['t'] - s['s']) <= 0:          # 뒤로는 안 감
            return
        if abs(new - goal[j]) >= ROLL_STEP or new == s['t']:
            goal[j] = new; rolls[0] += 1
            arm.commit_joint(goal, j, verify=(rolls[0] % 2 == 0) or new == s['t'])
            s['final_sent'] = new == s['t']

    imax = [0] * 4
    soft_cum = [0.0] * 4
    t_prev = [time.monotonic()]

    def commit_stats():
        c = sorted(arm.commit_s)
        return dict(n=len(c), median_ms=round(c[len(c) // 2] * 1000, 1) if c else None, max_ms=round(c[-1] * 1000, 1) if c else None,
                    soft_cum_s=[round(x, 2) for x in soft_cum])

    def sag_bias(i, now_p, ma):
        s = started[i]; j = s['j']; rem = s['t'] - now_p[j]
        goal[j] = s['t'] + max(-SAG_MAX, min(SAG_MAX, rem)); arm.commit_joint(goal, j, verify=True); s['final_sent'] = True
        log('phase_sag_bias', n=i + 1, joint=j + 1, present=now_p[j], target=s['t'], short=rem, goal=goal[j], current_ma=ma[:4])

    def hold(reason):
        try:
            cur = arm.present()[:4]; arm.commit(cur)
            log('held_at_present', reason=reason, present=cur, goal_before=list(goal), peak_current_ma=list(imax), lead_commits=rolls[0], commits=commit_stats())
        except R.CommFault:
            raise
        except Exception as e:  # noqa: BLE001
            log('hold_failed', reason=reason, error=repr(e))
        raise Hold(reason)

    try:
        start_phase(0, p); t_prev[0] = time.monotonic()
        while True:
            p, c = arm.state(); now = time.monotonic()
            ma = [round(x * MA_PER_UNIT) for x in c]
            imax[:] = [max(a, abs(b)) for a, b in zip(imax, ma[:4])]
            if any(abs(x) > limit_ma for x in ma[:4]):
                hold(f'current {ma} mA > {limit_ma}')
            dt_loop = now - t_prev[0]; t_prev[0] = now
            for j in range(4):
                if abs(ma[j]) > soft_ma:
                    soft_cum[j] += dt_loop
                    if soft_cum[j] > SOFT_CUM_S:
                        hold(f'joint{j + 1} above {soft_ma} mA for {soft_cum[j]:.1f}s cumulative > {SOFT_CUM_S}s (now {ma[j]} mA)')
            if now >= next_v[0]:
                v = arm.voltage(); next_v[0] = now + .5
                if v is None:
                    log('battery_unreadable_during_move')
                else:
                    vmin[0] = v if vmin[0] is None else min(vmin[0], v)
                    if v < V_MIN_RUN and BATTERY_CHECK:
                        hold(f'battery {v} V < {V_MIN_RUN} V during move')
            for i, s in started.items():
                if s.get('sup'):
                    continue
                j = s['j']; rem = s['t'] - p[j]
                if no_overshoot and s['t'] != s['s'] and -rem * (1 if s['t'] > s['s'] else -1) > END_TOL:
                    hold(f'fold_stop joint{j + 1} past phase target {s["t"]} by {abs(rem)} ticks > {END_TOL} (처짐·관성 넘침)')
                pp, pt = s['prev']
                if now - pt > .15:
                    v = abs(p[j] - pp) / (now - pt)
                    if v > 2.5 * speed + 40:
                        hold(f'joint{j + 1} speed {v:.0f} tick/s > 2.5x expected {speed:.0f}')
                    s['prev'] = (p[j], now)
                if abs(p[j] - s['last']) >= 2:
                    s['last'], s['last_t'] = p[j], now
                elif abs(rem) > 30 and now - s['last_t'] > STALL_S:
                    hold(f'joint{j + 1} stalled {rem} ticks from target {STALL_S}s (goal {goal[j]}, current {ma[j]} mA)')
                if not s['final_sent']:
                    roll(s, p, ma)
            if k + 1 < len(ph):
                s = started[k]; span = s['t'] - s['s']; rem = s['t'] - p[s['j']]
                done = (p[s['j']] - s['s']) / span if span else 1.0
                settled = now - s['last_t'] > SETTLE_S
                if mode == 'overlap':
                    go = done >= .75 or abs(rem) <= 40
                else:
                    go = abs(rem) <= END_TOL and (settled or not no_overshoot)   # fold_stop: 멈춘 뒤에만 다음 관절(넘침을 먼저 잡음)
                    if not go and abs(rem) <= SAG_MAX and settled and s['final_sent']:      # 처짐으로 멈춤: 모자란 만큼 더 주고 바로 다음
                        if no_overshoot:      # fold_stop: 목표를 넘겨 주지 않고 모자란 채 다음(안전 쪽 = 출발 쪽)
                            log('phase_short_no_bias', n=k + 1, joint=s['j'] + 1, present=p[s['j']], target=s['t'], short=rem, current_ma=ma[:4])
                        else:
                            sag_bias(k, p, ma)
                        go = True
                if go:
                    k += 1; start_phase(k, p)
                elif now > s['until']:
                    hold(f'joint{s["j"] + 1} phase {k + 1} not done in {s["lim"]}s: {rem} ticks short')
            else:
                err = [t - x for t, x in zip(target, p[:4])]
                moving = any(now - s['last_t'] < .4 for s in started.values() if not s.get('sup'))
                if all(abs(e) <= 12 for e in err) or not moving:
                    break
            if now > deadline:
                hold('did not arrive in time')
            time.sleep(.02)
        # 처짐(P 서보) 한 번만 보정: 목표에서 8 tick 넘게 모자란 관절만, ≤30 tick
        time.sleep(.3); p = arm.present()
        err = [t - x for t, x in zip(target, p[:4])]
        if no_overshoot:      # fold_stop: 끝 보정 없음. 넘침 > END_TOL·모자람 > SAG_MAX·안 움직일 관절 변화 > END_TOL이면 hold
            sgn = [(t > s0) - (t < s0) for t, s0 in zip(target, p_start)]
            over = [-e * d if d else abs(e) for e, d in zip(err, sgn)]
            short = [e * d for e, d in zip(err, sgn)]
            if any(o > END_TOL for o in over):
                hold(f'fold_stop past stop point {over} ticks > {END_TOL}')
            if any(x > SAG_MAX for x in short):
                hold(f'fold_stop short of stop point {short} ticks > {SAG_MAX}')
            log('done', fold_stop=True, present=p[:4], err=err, short=short, battery_min_v=vmin[0], peak_current_ma=imax, lead_commits=rolls[0],
                commits=commit_stats(), logical=[round(to_logical(t, o), 4) for t, o in zip(p[:4], off)],
                current_ma=[round(x * MA_PER_UNIT) for x in arm.currents()])
            return p
        if any(abs(e) > 8 for e in err):
            g2 = [t + (max(-30, min(30, e)) if abs(e) > 8 else 0) for t, e in zip(target, err)]
            arm.commit(g2); log('sag_correction', err=err, goal=g2); time.sleep(1.0); p = arm.present()
        err = [t - x for t, x in zip(target, p[:4])]
        if any(abs(e) > END_TOL for e in err):          # S1: 막혀 모자란 채 '도착' 처리 금지
            hold(f'end error {err} ticks > {END_TOL} after one sag correction')
        log('done', present=p[:4], err=[t - x for t, x in zip(target, p[:4])], battery_min_v=vmin[0], peak_current_ma=imax, lead_commits=rolls[0], commits=commit_stats(),
            logical=[round(to_logical(t, o), 4) for t, o in zip(p[:4], off)], current_ma=[round(x * MA_PER_UNIT) for x in arm.currents()])
        return p
    except KeyboardInterrupt:
        hold('Ctrl+C')


def boot_time():
    """이번 부팅 시각(epoch s, /proc/stat btime)."""
    for line in Path('/proc/stat').read_text().splitlines():
        if line.startswith('btime '):
            return float(line.split()[1])
    return None


def select_fold_ref(report_dir, btime):
    """-> (접힘 기준 이름 또는 None, 근거). 규칙(Lv3 FOLD-A7 ②, 12-10 조건 반영):
    이번 부팅(btime 뒤)의 smooth 펴기 보고서(to = front/capture) 중 status reached인 **가장 최근 하나만** 본다
    (stopped·refused·hold 보고서는 근거로 안 씀, 더 오래된 reached로 내려가지 않음).
    그 start.present가 접힘 기록(FOLD_REFS) 하나와 관절마다 ≤ FOLD_MATCH_TICKS → 그 기록. 아니면 거부.
    근거: 그 자세가 이번 부팅에 팔이 실제로 놓여 있던 접힘 자세이고, 그 자세로 접기 경로 FCL을 계산했다.
    그 보고서 뒤의 다른 팔 이동(v13m·search_spin 등)은 따지지 않는다 — 출발 자세 ±FOLD_START_TOL 확인만 있으면 된다(근거에 기록).
    보고서 파일 SHA256을 근거에 남긴다. 사람이 기준을 고르는 칸은 두지 않는다."""
    if btime is None:
        return None, dict(why='부팅 시각을 못 읽음')
    seen = []
    for f in sorted(Path(report_dir).glob('smooth_*.json'), key=lambda x: x.stat().st_mtime, reverse=True):
        if f.stat().st_mtime < btime:
            continue
        try:
            raw = f.read_bytes(); d = json.loads(raw)
        except Exception:  # noqa: BLE001
            continue
        st = next((e for e in d.get('events', []) if e.get('kind') == 'start'), None)
        if not st or d.get('to') not in TARGETS:
            continue
        pr = st['present'][:4]
        dev = {k: max(abs(a - b) for a, b in zip(pr, v)) for k, v in FOLD_REFS.items()}
        best = min(dev, key=dev.get)
        row = dict(report=f.name, sha256=hashlib.sha256(raw).hexdigest(), status=d.get('status'), start=pr, nearest=best, max_dev=dev[best])
        seen.append(row)
        if d.get('status') != 'reached':
            continue                                     # stopped 등은 근거 아님(목록에만)
        later = sorted(x.name for pat in ('pick_*.json', 'smooth_*.json', 'unfold_*.json')
                       for x in Path(report_dir).glob(pat) if x.stat().st_mtime > f.stat().st_mtime and x != f)
        note = ('이 보고서 뒤의 다른 팔 이동은 따지지 않음 — fold_stop은 출발 자세(정면·B ±%d tick)만 확인하고 시작' % FOLD_START_TOL)
        if dev[best] <= FOLD_MATCH_TICKS:
            return best, dict(report=f.name, report_sha256=row['sha256'], status='reached', start=pr, ref_ticks=FOLD_REFS[best],
                              max_dev=dev[best], later_reports_same_dir=later, later_arm_moves_note=note, checked=seen)
        return None, dict(why=f'이번 부팅 가장 최근 reached 펴기 보고서 {f.name}의 시작 자세가 접힘 기록과 관절마다 ≤{FOLD_MATCH_TICKS} tick이 아님'
                              ' → 손으로 접는다', checked=seen)
    return None, dict(why='이번 부팅 smooth 펴기 보고서 중 reached가 없음(v13m으로 폈거나 smooth가 멈춤) → 손으로 접는다', checked=seen)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--to', choices=sorted(TARGETS) + ['fold_stop'], required=True,
                    help='fold_stop(12-10 Lv3 FOLD-A7): 정면·B에서 멈출 지점까지만 역순 접기. 그 뒤는 사람이 받치고 끄고 손으로 접음')
    ap.add_argument('--vel', type=int, default=12, help='서보 프로파일 속도(0.229 rpm 단위, 12≈16°/s; v13m은 8). Lv3: 첫 실물 12')
    ap.add_argument('--mode', choices=['sequential', 'overlap'], default='sequential',
                    help='sequential: 앞 관절 ≤12 tick 도착 즉시 다음(dwell 0). overlap: 75%%에서 다음(F 경로 FCL 통과 때만)')
    ap.add_argument('--acc', type=int, default=4, help='서보 프로파일 가속(214.6 rev/min² 단위; v13m은 3)')
    ap.add_argument('--current-limit-ma', type=float, default=900.)
    ap.add_argument('--lead', type=int, default=60, help='목표를 현재 위치에서 최대 이만큼(tick) 앞에만 둠(30..80)')
    ap.add_argument('--soft-ma', type=float, default=700., help='이 전류를 넘으면 앞선 목표를 앞당기지 않음')
    ap.add_argument('--device', default='/dev/opencr')
    ap.add_argument('--min-start-v', type=float, default=V_MIN_START,
                    help='시작 전압 하한(기본 12.0). 사용자 12-10 결정: 사람이 직접 낮출 수 있음, 11.5(실행 중 hold 기준) 미만 불가. 보고서에 기록')
    ap.add_argument('--no-battery-check', action='store_true',
                    help='12-10 밤 사용자 결정("unfold only 배터리 조건 없애"): 시작 전압 거부·이동 중 11.5 V hold를 끔. '
                         '전압은 0.5 s마다 읽어 기록·보고서에 남김. 전류·멈춤·Ctrl+C 정지는 그대로. unfold_only.sh만 넘김')
    a = ap.parse_args(argv)
    globals()['BATTERY_CHECK'] = not a.no_battery_check
    if not (V_MIN_RUN <= a.min_start_v <= V_MIN_START):
        raise SystemExit(f'--min-start-v {V_MIN_RUN}..{V_MIN_START} 만 허용')
    globals()['V_MIN_START'] = a.min_start_v    # run()의 시작 검사만 바뀜. 실행 중 < 11.5 V hold는 그대로
    if not (30 <= a.lead <= 80 and 300 <= a.soft_ma < a.current_limit_ma <= 900):
        raise SystemExit('lead 30..80, 300 ≤ soft-ma < current-limit-ma ≤ 900 만 허용')
    if not (4 <= a.vel <= 16 and 2 <= a.acc <= 6):
        raise SystemExit('vel 4..16, acc 2..6 만 허용')
    free_mb = shutil.disk_usage(str(Path.home())).free / 2**20
    if free_mb < MIN_FREE_MB:
        raise SystemExit(f'시작 거부(쓰기 0): Pi 디스크 여유 {free_mb:.0f} MB < {MIN_FREE_MB} MB → 먼저 정리')
    ok, why = drive_mode_ok()
    if not ok:
        raise SystemExit('Drive Mode 근거 부족 → 쓰지 않음: ' + why)
    fold_ref = fold_evidence = None
    if a.to == 'fold_stop':
        if a.mode != 'sequential':
            raise SystemExit('fold_stop은 sequential만')
        fold_ref, fold_evidence = select_fold_ref(DEMO / 'reports', boot_time())
        if fold_ref is None:
            raise SystemExit('fold_stop 시작 거부(쓰기 0): ' + fold_evidence['why'] + ' | 살펴본 보고서: '
                             + json.dumps(fold_evidence.get('checked', []), ensure_ascii=False))
    import r6_capture_move as RCM
    from r6_pose_operator import idle_robot, load_reviewed_sdk
    from opencr_readonly import serial_users, exclusive
    poses = json.loads((Path.home() / 'arm_poses.json').read_text())
    off = [float(poses['_j1_front'])] + [float(v) for v in poses['_offsets']]
    idle_robot()
    device = RCM.same_device(a.device)
    if serial_users(device):
        raise SystemExit('OpenCR 포트를 다른 프로그램이 쓰는 중(launch를 먼저 끄세요)')
    sdk, _ = load_reviewed_sdk(V13M / 'reviewed_sdk_sources.json')
    events = []

    def log(kind, **kw):
        events.append(dict(t=round(time.monotonic(), 3), kind=kind, **kw)); print(kind, json.dumps(kw, ensure_ascii=False), flush=True)

    print(f'팔 → {a.to} {TARGETS.get(a.to, fold_ref)} (vel {a.vel}, acc {a.acc}, {a.mode}). Drive Mode: {why}. 이상하면 Ctrl+C = 그 자리 정지(토크 유지).', flush=True)
    if a.no_battery_check:
        log('battery_check_disabled', basis='사용자 12-10 밤 결정: "unfold only 배터리 조건 없애"', run_hold_v_ignored=V_MIN_RUN)
    if a.min_start_v < 12.0:
        log('min_start_v_lowered', min_start_v=a.min_start_v, default=12.0, run_hold_v=V_MIN_RUN,
            basis='사용자 12-10 결정: "배터리 모자르다는데 그냥 진행시켜줘. 저정도면충분해"')
    if fold_ref:
        print(f'fold_stop: 접힘 기준 {fold_ref} — 근거 {json.dumps(fold_evidence, ensure_ascii=False)}. 멈출 지점에서 끝(토크 유지). '
              '그 뒤: 팔을 받친다 → 정상 종료·전원 OFF → 손으로 마저 접는다.', flush=True)
    port = None; locked = False; status = 'failed'; err = None
    try:
        port = sdk.PortHandler(device)
        if not port.setBaudRate(1000000):
            raise RuntimeError('serial open/baud failed')
        exclusive(port, True); locked = True
        RCM.READ[BATTERY_ADDR] = 4          # 이 프로세스 안에서만 읽기 허용 추가(v13m 파일은 그대로)
        RCM.WRITE[GRIP_COMMIT_ADDR] = 1     # 12-08: 그리퍼 커밋(221)만 이 프로세스에 추가(그리퍼가 .019 끝일 때만 씀)
        bus = RCM.Bus(port, sdk.PacketHandler(2.0))
        run(Arm(bus, RCM, log), RCM, off, TARGETS.get(a.to), a.vel, a.acc, a.current_limit_ma, log, a.mode, a.lead, a.soft_ma, fold_ref=fold_ref)
        status = 'reached'
    except Refused as e:
        err = repr(e); status = 'refused'
    except BaseException as e:  # noqa: BLE001
        err = repr(e); status = 'stopped'
    finally:
        if port is not None:
            try:
                if locked:
                    exclusive(port, False)
            finally:
                port.closePort()
    out = Path.home() / 'p3_demo_search' / 'reports'; out.mkdir(parents=True, exist_ok=True)
    path = out / time.strftime(f'smooth_{a.to}_%Y%m%dT%H%M%S.json')   # fold_stop → smooth_fold_stop_*.json(펴기 기준 찾기에서 빠짐: to가 TARGETS 밖)
    write_synced(path, json.dumps(dict(status=status, error=err, to=a.to, vel=a.vel, acc=a.acc, mode=a.mode, lead=a.lead, soft_ma=a.soft_ma, min_start_v=a.min_start_v, battery_check=not a.no_battery_check,
                                       battery_v_opencr=[e for e in events if e['kind'] == 'battery'][:1],
                                       free_mb_at_start=round(free_mb), drive_mode=why, fold_ref=fold_ref, fold_evidence=fold_evidence,
                                       events=events), indent=1, ensure_ascii=False))
    bat = next((e for e in events if e['kind'] == 'battery'), {})
    bias = [(e['joint'], e['short'], max(e['current_ma'])) for e in events if e['kind'] == 'phase_sag_bias']
    done = next((e for e in events if e['kind'] == 'done'), {})
    held = next((e for e in events if e['kind'] == 'held_at_present'), {})
    print('요약:', json.dumps(dict(battery_raw=bat.get('raw'), battery_v=bat.get('volt'), battery_min_v=done.get('battery_min_v'),
                                 sag_bias_joint_short_maxmA=bias, peak_current_ma=done.get('peak_current_ma') or held.get('peak_current_ma'),
                                 lead_commits=done.get('lead_commits', held.get('lead_commits')),
                                 throttled=sum(e['kind'] == 'lead_throttled' for e in events),
                                 commits=done.get('commits') or held.get('commits'), end_err=done.get('err')),
                            ensure_ascii=False))
    print(json.dumps(dict(status=status, error=err, report=str(path)), ensure_ascii=False))
    if status == 'refused':
        print('시작 거부(아무 관절도 움직이지 않음): ' + str(err))
    elif status != 'reached':
        print('완료 안 됨. 팔은 토크 ON으로 그 자리를 유지합니다. 전원·토크를 끄지 말고 받칠 준비를 하세요. '
              f'보고서 {path}')
    return 0 if status == 'reached' else 2


if __name__ == '__main__':
    sys.exit(main())
