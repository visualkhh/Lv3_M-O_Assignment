"""K3 v2 (L3-52 P2 α): 둘러보기 지점 계획 v2. 순수 로직, 모의·설계 전용(operational=False). 2026-12-08 세션 「VLA 261208 1」.

v1(b560489d, 보존)과 다른 점(L3-52 P2 α):
- 접근 정렬 자리에서 제자리 회전이 있으면, 회전 구간 모든 방향의 E4 회전 원 칸 합집합(그 방향의 줄인 차체 칸 제외 =
  게이트와 같은 usable 정의)을 필요 칸으로 본다(turn_disk_union).
- 결과에 approach_allowed를 둔다: 'not_needed'·'planned'만 True. planned_short·no_gain·no_optimistic_path면 호출자는
  지점을 들르지도, 접근하지도 않고 정지한다(fail-closed, 사유 표식).

(아래는 v1 설명 그대로)

질문: 집으러 가기 전에, 집은 자리(pickup)에서 수거함 자리(goal)로 돌아갈 길을 '본 칸'만으로 낼 수 있을 것인가.
모자라면, 앞으로 지나갈 접근 직선 위에서 정지 둘러보기 지점(바퀴 0, 빈 그리퍼 j1 스윕)을 최대 CAP개 고른다.

이 파일은 '어디서 둘러볼지'만 제안한다. 결정은 하지 않는다:
- 지점까지의 이동은 호출자가 base_motion_gate(gated_twist)로만 한다(L3-47 K3 조건 1).
- 둘러보기 자체는 look_around_rules_v1을 바꾸지 않고 그대로 쓴다(조건 2). 여기 시야 예측은 명목 카메라 모형(가림 없음)이며
  실제 근거는 둘러보기 뒤 EvidenceMap에 들어간 칸뿐이다.
- 최종 판정은 지금처럼 집기 전 lock_return(carry_route_gate.authorize)이다. 예측이 모자라도 여기서 통과시키지 않는다.
- 지점 수 상한 CAP = 3(작업 하나당, 조건 3, 실행 전 고정).

낙관 경로: 본 칸 ∪ 예측 칸 ∪ (영역 안의 미지 칸 − 알려진 막힘)으로 계획한 돌아갈 길. 그 경로의 외곽 쓸기 칸 중 아직 못 본 칸이
'필요 칸'이다. 지점은 그 칸을 가장 많이 덮는 것부터 욕심껏 고른다(같으면 접근 직선의 앞쪽).
"""
import math

OPERATIONAL = False
PLANNER_ID = 'look_waypoint_planner_v2'
TURN_STEP_RAD = .01           # 회전 구간 방향 표본 간격(게이트 1 tick = .20 rad/s × .05 s)
APPROACH_OK = ('not_needed', 'planned')
CAP = 3                       # 작업 하나당 둘러보기 지점 상한(L3-47 K3 조건 3, 실행 전 고정)
SPACING_M = .05               # 접근 직선 위 후보 간격
REGION_PAD_M = .80            # 낙관 계획 영역 = 출발·목표 상자 + 이만큼
END_CLEAR_M = .05             # 직선 양 끝(지금 정지 자리·접근 정렬 자리)에서 이만큼 떨어진 후보만


def _wrap(a): return math.atan2(math.sin(a), math.cos(a))


def line_candidates(a, b, spacing=SPACING_M, end_clear=END_CLEAR_M, include_b=False):
    """a→b 직선 위 후보 자세 (x, y, 직선 방향). 양 끝 end_clear 안은 뺀다(a는 이미 둘러본 자리, b는 접근 정렬 자리).
    include_b: b에서 제자리 회전이 필요하면 b 자체도 후보(run1 K3_S3: b의 회전 원이 안 보여 E4 거부)."""
    L = math.hypot(b[0] - a[0], b[1] - a[1])
    if L <= 2 * end_clear: return [(b[0], b[1], math.atan2(b[1] - a[1], b[0] - a[0]))] if include_b and L > 1e-9 else []
    h = math.atan2(b[1] - a[1], b[0] - a[0]); n = int((L - 2 * end_clear) / spacing + 1e-9)
    out = []
    for k in range(n + 1):
        s = end_clear + k * spacing
        if s > L - end_clear + 1e-9: break
        out.append((a[0] + s * math.cos(h), a[1] + s * math.sin(h), h))
    if include_b: out.append((b[0], b[1], h))
    return out


def turn_disk_union(center, h0, h1, disk_cells, body_cells, cell_of, step=TURN_STEP_RAD):
    """center (x, y)에서 방향 h0 → h1(짧은 쪽) 제자리 회전 동안 E4가 읽는 칸의 합집합(지도 칸).
    disk_cells: base 기준 회전 원 칸 중심 목록. body_cells(pose) → 그 자세의 게이트 usable 차체 칸(빼 줌)."""
    da = _wrap(h1 - h0); n = max(1, math.ceil(abs(da) / step)); out = set()
    for k in range(n + 1):
        h = h0 + da * k / n; c, s = math.cos(h), math.sin(h)
        out |= {cell_of(center[0] + c * x - s * y, center[1] + s * x + c * y) for x, y in disk_cells} - set(body_cells((center[0], center[1], h)))
    return out


def region_cells(p, q, res, pad=REGION_PAD_M):
    x0, x1 = min(p[0], q[0]) - pad, max(p[0], q[0]) + pad; y0, y1 = min(p[1], q[1]) - pad, max(p[1], q[1]) + pad
    return {(i, j) for i in range(math.floor(x0 / res), math.ceil(x1 / res)) for j in range(math.floor(y0 / res), math.ceil(y1 / res))}


def plan(*, usable, known_bad, item_cells, pickup, goal, line_a, line_b, predicted_fixed, view_sweep, need, planner, res,
         cap=CAP, region_pad=REGION_PAD_M, extra_need=frozenset(), include_b=False):
    """usable: 지금 carry_cells. known_bad: 카메라 막힘·라이다·치운 물품 칸(낙관 계획에서도 뺌). item_cells: 집을 물품 자리(집기 전
    질문과 같게 허용). pickup: 집는 자세. goal: 돌아갈 목표 자세. line_a→line_b: 지금 정지 자리→접근 정렬 자리(앞으로 지날 직선).
    predicted_fixed: 어차피 볼 칸의 예측(집기 전 둘러보기 등). view_sweep(pose) → 그 자리 정지 둘러보기의 예측 칸.
    need(path) → 그 경로의 외곽 쓸기 칸(게이트와 같은 함수·넓힘). planner(cells, start, goal) → 경로 또는 None.
    extra_need: 경로와 별도로 꼭 봐야 할 칸(접근 정렬 자리 b의 E4 회전 원 등, run1 뒤 추가). include_b: b도 후보.

    돌려줌: dict(points, missing_before, missing_after_pred, reason, path_kind). reason:
      'not_needed'          예측만으로 본 칸 경로가 이미 됨(지점 0)
      'planned'             지점을 골랐고 예측상 본 칸 경로가 됨
      'planned_short'       지점 CAP개로도 예측상 모자람(지점은 그대로 들르고, 최종 판정은 lock_return이 함)
      'no_optimistic_path'  미지 칸을 다 열어도 길 없음(지점 0)
      'no_gain'             어떤 후보도 필요 칸을 못 덮음(지점 0)"""
    known = set(usable) | set(predicted_fixed)
    extra = set(extra_need) - set(item_cells)
    p0 = planner(known | set(item_cells), pickup, goal)
    if p0 is not None and not (need(p0) - known - set(item_cells)) and not (extra - known):
        return dict(points=[], missing_before=0, missing_after_pred=0, reason='not_needed', path_kind='known', approach_allowed=True)
    opt = (known | region_cells(pickup, goal, res, region_pad)) - set(known_bad)
    po = planner(opt | set(item_cells), pickup, goal)
    if po is None:
        return dict(points=[], missing_before=None, missing_after_pred=None, reason='no_optimistic_path', path_kind=None, approach_allowed=False)
    miss = (need(po) | extra) - known - set(item_cells); m0 = len(miss)
    cands = [(k, c, view_sweep(c)) for k, c in enumerate(line_candidates(line_a, line_b, include_b=include_b))]
    chosen = []
    while miss and len(chosen) < cap:
        best = max(((len(miss & v), -k, k, c, v) for k, c, v in cands if k not in {q[0] for q in chosen}), default=None)
        if best is None or best[0] == 0: break
        _, _, k, c, v = best; chosen.append((k, c)); miss -= v; known |= v
    if not chosen:
        return dict(points=[], missing_before=m0, missing_after_pred=m0, reason='no_gain', path_kind='optimistic', approach_allowed=False)
    p1 = planner(known | set(item_cells), pickup, goal)
    ok = p1 is not None and not (need(p1) - known - set(item_cells)) and not (extra - known)
    pts = [c for _, c in sorted(chosen)]                                   # 접근 직선 순서대로 들른다(되돌아가지 않음)
    return dict(points=pts, missing_before=m0, missing_after_pred=0 if ok else len(miss),
                reason='planned' if ok else 'planned_short', path_kind='optimistic', approach_allowed=ok)
