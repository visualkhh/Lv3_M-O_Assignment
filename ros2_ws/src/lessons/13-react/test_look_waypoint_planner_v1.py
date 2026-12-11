"""K3 둘러보기 지점 계획(look_waypoint_planner_v1) 단위 시험. 가짜 격자·가짜 계획기만(장치·ROS 없음)."""
import math
import unittest

import look_waypoint_planner_v1 as LW

R = .1   # 가짜 격자 칸 크기


def cell(x, y): return (math.floor(x / R), math.floor(y / R))


def row(y, x0, x1): return {(i, math.floor(y / R)) for i in range(math.floor(x0 / R), math.ceil(x1 / R))}


def planner_straight(cells, a, b):
    """가짜 계획기: a→b 직선(y 같음)의 칸이 모두 cells 안이면 [a, b], 아니면 y=+.5 우회로(칸 있으면)."""
    if row(a[1], min(a[0], b[0]), max(a[0], b[0])) <= cells: return [a, b]
    up = row(.55, min(a[0], b[0]), max(a[0], b[0]))
    return [a, (a[0], .55, 0.), (b[0], .55, 0.), b] if up <= cells else None


def need_of(path):
    out = set()
    for p, q in zip(path, path[1:]):
        if abs(p[1] - q[1]) < 1e-9: out |= row(p[1], min(p[0], q[0]), max(p[0], q[0]))
    return out


def sweep_x(radius):
    """가짜 둘러보기: 자리에서 x 방향 ±radius 안의 y=.05 줄 칸만 본다."""
    return lambda pose: row(.05, pose[0] - radius, pose[0] + radius)


BASE = dict(item_cells=set(), pickup=(2., .05, 0.), goal=(0., .05, math.pi), line_a=(0., .05, 0.), line_b=(1.7, .05, 0.),
            need=need_of, planner=planner_straight, res=R)


class Planner(unittest.TestCase):
    def test_not_needed_when_known_covers(self):
        r = LW.plan(usable=row(.05, 0., 2.), known_bad=set(), predicted_fixed=set(), view_sweep=sweep_x(.3), **BASE)
        self.assertEqual((r['reason'], r['points']), ('not_needed', []))

    def test_points_cover_missing_in_line_order_and_cap(self):
        r = LW.plan(usable=row(.05, 0., .3), known_bad=set(), predicted_fixed=row(.05, 1.7, 2.), view_sweep=sweep_x(.3), **BASE)
        self.assertEqual(r['reason'], 'planned'); self.assertLessEqual(len(r['points']), LW.CAP)
        xs = [p[0] for p in r['points']]; self.assertEqual(xs, sorted(xs))
        self.assertTrue(all(abs(p[2]) < 1e-9 for p in r['points']))              # 직선 방향(도착 뒤 회전 없음)

    def test_cap_short(self):
        r = LW.plan(usable=set(), known_bad=set(), predicted_fixed=set(), view_sweep=sweep_x(.15), **BASE)
        self.assertEqual(r['reason'], 'planned_short'); self.assertEqual(len(r['points']), LW.CAP); self.assertGreater(r['missing_after_pred'], 0)

    def test_cap_argument_respected(self):
        r = LW.plan(usable=set(), known_bad=set(), predicted_fixed=set(), view_sweep=sweep_x(.15), cap=1, **BASE)
        self.assertEqual(len(r['points']), 1)

    def test_no_optimistic_path(self):
        bad = row(.05, .9, 1.1) | row(.55, .9, 1.1)
        r = LW.plan(usable=set(), known_bad=bad, predicted_fixed=set(), view_sweep=sweep_x(.3), **BASE)
        self.assertEqual((r['reason'], r['points']), ('no_optimistic_path', []))

    def test_no_gain(self):
        r = LW.plan(usable=set(), known_bad=set(), predicted_fixed=set(), view_sweep=lambda p: set(), **BASE)
        self.assertEqual((r['reason'], r['points']), ('no_gain', []))

    def test_known_bad_forces_detour_need(self):
        """직선이 알려진 막힘이면 낙관 경로는 우회로이고, 직선 칸만 보는 지점은 이득 0."""
        r = LW.plan(usable=set(), known_bad=row(.05, .9, 1.1), predicted_fixed=set(), view_sweep=sweep_x(.3), **BASE)
        self.assertEqual(r['reason'], 'no_gain')

    def test_inputs_not_mutated(self):
        u, b, pf = row(.05, 0., .3), {cell(5., 5.)}, row(.05, 1.7, 2.); u0, b0, pf0 = set(u), set(b), set(pf)
        LW.plan(usable=u, known_bad=b, predicted_fixed=pf, view_sweep=sweep_x(.3), **BASE)
        self.assertEqual((u, b, pf), (u0, b0, pf0))

    def test_extra_need_turn_disk_and_include_b(self):
        """run1 K3_S3 뒤 추가: 접근 정렬 자리 b의 회전 원(extra_need)이 안 보이면 경로가 다 보여도 'not_needed'가 아니고,
        b 자체가 후보가 되어 그것을 덮는다."""
        disk = row(.35, 1.6, 1.8)
        r = LW.plan(usable=row(.05, 0., 2.), known_bad=set(), predicted_fixed=set(), view_sweep=lambda p: row(.35, p[0] - .1, p[0] + .1),
                    extra_need=disk, include_b=True, **BASE)
        self.assertEqual(r['reason'], 'planned'); self.assertEqual(len(r['points']), 1); self.assertGreaterEqual(r['points'][0][0], 1.6)
        r2 = LW.plan(usable=row(.05, 0., 2.), known_bad=set(), predicted_fixed=set(), view_sweep=lambda p: set(), extra_need=disk, **BASE)
        self.assertEqual(r2['reason'], 'no_gain')
        self.assertEqual(LW.line_candidates((0., 0., 0.), (1., 0., 0.), include_b=True)[-1], (1., 0., 0.))

    def test_line_candidates_exclude_ends(self):
        c = LW.line_candidates((0., 0., 0.), (1., 0., 0.))
        self.assertAlmostEqual(c[0][0], LW.END_CLEAR_M); self.assertLessEqual(c[-1][0], 1. - LW.END_CLEAR_M + 1e-9)
        self.assertEqual(LW.line_candidates((0., 0., 0.), (.08, 0., 0.)), [])

    def test_constants_fixed(self):
        self.assertEqual(LW.CAP, 3); self.assertFalse(LW.OPERATIONAL)
        src = __import__('pathlib').Path(LW.__file__).read_text(encoding='utf-8')
        for w in ('twist', 'publish', 'rclpy', 'look_around_rules_v1 as'): self.assertNotIn(w, src.split('"""', 2)[2])   # 출력·ROS 없음


if __name__ == '__main__':
    unittest.main()
