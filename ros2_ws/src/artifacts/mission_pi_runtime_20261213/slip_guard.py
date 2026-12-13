"""SLIP-GUARD-01(12-11 Lv3 조건부 승인·사용자 결정): 바퀴는 도는데 차체가 덜 돎(선 걸림·끼임·미끄러짐) 감지.

사용자(12-11): "선당김되면 차체에 혹은 바퀴에 문제생겼다고 판단하고 멈춰" → 걸리면 정지·종료 15.
판정 재료는 search_spin의 라이다 위치 보정(LO) 정합 결과를 그대로 씀(새 정합 없음):
  job D = 키프레임→지금 odom 변화, T = 같은 구간 라이다 정합 변화(nav_seen.icp2d).
구간 = 같은 방향 바퀴 명령이 이어지는 동안(정지 명령은 구간을 끊지 않음, 방향·종류가 바뀌면 끊음).
  키프레임이 앞 구간 움직임이 끝난 때(+LAG)보다 앞이면 그 정합은 뺌(사이 정지만 걸친 키프레임은 넣음 — 정지는 둘 다 0).
회전은 구간 전체 합이 아니라 최근 키프레임부터 거꾸로 더한 창(|odom| ROT_MIN~ROT_WIN)마다 봄:
  긴 찾기 회전(수백 °) 끝에 갑자기 걸려도 앞의 정상 회전에 묻히지 않게(실물 155758·104156).
같은 키프레임의 정합이 다시 오면(LO 실패 뒤 같은 키프레임으로 재시도) 앞 값을 바꿔 넣음(겹쳐 세지 않음).
품질(rms ≤ RMS_MAX·짝 ≥ FRAC_MIN) 밖이면 판정에 안 넣고 '판정 불가'로 셈(LO 자체의 '이동 차이' 실패 기준은 안 봄).
회전: |odom| ≥ ROT_MIN이고 |odom − 라이다| > max(ROT_ABS, ROT_REL·|odom|) → 정지(Lv3 Q4).
직선: |odom| ≥ TR_MIN이고 라이다 < TR_FRAC·odom → 첫 판은 기록만(Lv3 §5-3: scan72 재생으론 거짓 정지를 못 가림).
아래 값은 모두 Claude 제안값(사용자 결정 아님), 근거: 실물 pick json 165개 LO 회전 재생 묶음 279 거짓 0(SLIP_GUARD_REQUEST §5).
"""
import math

ROT_MIN = math.radians(30.0)   # 창 최소: 15°면 성공 실행(094239 .71~.76·154824 .66 한두 키프레임)도 걸림 → 30°(재생 §5-4)
ROT_ABS = math.radians(6.0)
ROT_REL = 0.25
ROT_WIN = math.radians(60.0)   # 거꾸로 더하는 창 상한
TR_MIN = 0.08
TR_FRAC = 0.50
RMS_MAX = 0.02
FRAC_MIN = 0.80
LAG = 0.15          # 명령 바뀐 뒤 차체가 따라오는 시간(s) — 이보다 앞 키프레임은 앞 구간 것으로 봄
STOP_ROT = True     # 회전은 바로 정지
STOP_TRANS = False  # 직선은 첫 판 기록만


def mode_of(vx, wz):
    """바퀴 명령 → 구간 종류. None = 정지(구간 안 끊음), 'mix' = 호(판정 안 함)."""
    if not vx and not wz:
        return None
    if abs(vx) < 0.005 and abs(wz) > 0.05:
        return 'r+' if wz > 0 else 'r-'
    if abs(vx) > 0.01 and abs(wz) < 0.1:
        return 't+' if vx > 0 else 't-'
    return 'mix'


class SlipJudge:
    def __init__(self, stop_rot=STOP_ROT, stop_trans=STOP_TRANS):
        self.stop_rot, self.stop_trans = stop_rot, stop_trans
        self.mode = None
        self.seg_t = None      # 이보다 앞 키프레임은 뺌(scan stamp와 같은 시계)
        self.stop_t = None     # 지금 구간 움직임이 멈춘 시각(정지 명령), 다시 같은 방향으로 움직이면 None
        self.seg_n = 0
        self.parts = []        # 지금 구간 [키프레임 id, odom, 라이다]: 회전이면 rad, 직선이면 진행 방향 m — 같은 키프레임 재시도면 마지막을 바꿔 넣음
        self.n_add = self.n_bad = self.n_skip = 0
        self.n_unjudged_move = 0   # LO 쉼·꺼짐·죽음 동안 움직인 구간 수(판정 불가로 기록, Lv3 조건 2)
        self.hit = None
        self.trans_flags = []      # 직선 기록만(정지 안 함)
        self.worst_rot = None      # 회전 구간 중 차 비율이 가장 컸던 것(기록)

    # ---- 명령 쪽 ----
    def on_cmd(self, vx, wz, t):
        m = mode_of(vx, wz)
        if m is None:
            if self.mode is not None and self.stop_t is None:
                self.stop_t = t
            return
        if m == self.mode:
            self.stop_t = None
            return
        if self.mode is None:
            self.seg_t = float('-inf')   # 첫 움직임: 그 전엔 정지뿐
        else:
            self.seg_t = (self.stop_t if self.stop_t is not None else t) + LAG
        self.mode = m
        self.stop_t = None
        self.seg_n += 1
        self.parts = []

    def note_unjudged(self):
        self.n_unjudged_move += 1

    # ---- 정합 쪽 ----
    def _sums(self):
        return sum(q[1] for q in self.parts), sum(q[2] for q in self.parts)

    def add(self, kf_id, kf_t, D, T, rms, frac):
        """D·T = (dx, dy, dth) 키프레임 기준. 정지해야 하면 사유 dict, 아니면 None."""
        if self.mode is None or self.mode == 'mix' or self.seg_t is None or self.hit is not None:
            self.n_skip += 1
            return None
        if kf_t < self.seg_t:
            self.n_skip += 1   # 키프레임이 앞 구간에 걸침 → 뺌
            return None
        if T is None or not (rms <= RMS_MAX) or not (frac >= FRAC_MIN):
            self.n_bad += 1
            return None
        rot = self.mode[0] == 'r'
        if rot:
            o, l = D[2], T[2]
        else:
            # 직선: 진행 방향(키프레임 x축) 거리
            o, l = D[0], T[0]
        if self.parts and self.parts[-1][0] == kf_id:
            self.parts[-1] = [kf_id, o, l]
        else:
            self.parts.append([kf_id, o, l])
        self.n_add += 1
        if rot:
            so = sl = 0.0
            for i in range(len(self.parts) - 1, -1, -1):
                so += self.parts[i][1]; sl += self.parts[i][2]
                if abs(so) > ROT_WIN + 1e-9 and i < len(self.parts) - 1:
                    break
                if abs(so) < ROT_MIN:
                    continue
                diff = abs(so - sl)
                lim = max(ROT_ABS, ROT_REL * abs(so))
                rec = dict(kind='회전', mode=self.mode, seg=self.seg_n, odom_deg=round(math.degrees(so), 1),
                           lidar_deg=round(math.degrees(sl), 1), diff_deg=round(math.degrees(diff), 1), lim_deg=round(math.degrees(lim), 1),
                           kf_n=len(self.parts) - i)
                if self.worst_rot is None or diff / lim > self.worst_rot['diff_deg'] / self.worst_rot['lim_deg']:
                    self.worst_rot = rec
                if diff > lim and self.stop_rot:
                    self.hit = rec
                    return rec
            return None
        so, sl = self._sums()
        if abs(so) >= TR_MIN:
            sgn = 1.0 if so > 0 else -1.0
            if sl * sgn < TR_FRAC * abs(so):
                rec = dict(kind='직선', mode=self.mode, seg=self.seg_n, odom_m=round(so, 3), lidar_m=round(sl, 3))
                if not self.trans_flags or self.trans_flags[-1]['seg'] != self.seg_n:
                    self.trans_flags.append(rec)
                else:
                    self.trans_flags[-1] = rec
                if self.stop_trans:
                    self.hit = rec
                    return rec
        return None

    def summary(self):
        return dict(add=self.n_add, bad=self.n_bad, skip=self.n_skip, segs=self.seg_n, unjudged_moves=self.n_unjudged_move,
                    hit=self.hit, worst_rot=self.worst_rot, trans_record_only=self.trans_flags[-20:],
                    values=dict(rot_min_deg=round(math.degrees(ROT_MIN), 1), rot_abs_deg=round(math.degrees(ROT_ABS), 1), rot_rel=ROT_REL, rot_win_deg=round(math.degrees(ROT_WIN), 1),
                                tr_min=TR_MIN, tr_frac=TR_FRAC, rms_max=RMS_MAX, frac_min=FRAC_MIN, lag_s=LAG,
                                stop_rot=self.stop_rot, stop_trans=self.stop_trans, who='Claude 제안값'))
