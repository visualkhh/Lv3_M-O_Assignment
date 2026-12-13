"""Offline checks of tools/unmapped_cloud.py (no ROS): which lidar returns are grown for the Nav2 costmaps.

  python3 -m pytest -q tools/test_unmapped_cloud.py
"""

import importlib.util
from pathlib import Path
import sys
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import unmapped_cloud as U      # noqa: E402
import mission_geometry as G    # noqa: E402  (unmapped_cloud put learning/ on the path)


def room(size=2., res=.025):
    """A size x size m square room, walls one cell thick, origin (0, 0)."""
    n = int(round(size/res))
    occ = np.zeros((n, n), bool)
    occ[0, :] = occ[-1, :] = occ[:, 0] = occ[:, -1] = True
    return dict(occ=occ, free=~occ, res=res, origin=np.array([0., 0.]), shape=occ.shape)


class Grown(unittest.TestCase):
    def setUp(self):
        self.m = room()
        self.field = G.distance_field(self.m)
        self.T = G.SE2(0., 1., 1.)                      # lidar in the middle of the room, looking along +x
        self.wall = np.c_[np.full(9, .975), np.linspace(-.2, .2, 9)]       # the +x wall (map x 1.975)
        self.pet = np.c_[np.full(3, .48), [-.01, 0., .01]]                 # an upright PET's top, 0.48 m ahead

    def test_disc_fills_every_cell_within_the_radius(self):
        off = U.disc_offsets()
        self.assertLessEqual(np.linalg.norm(off, axis=1).max(), U.GROW + 1e-9)
        g = np.mgrid[-U.GROW:U.GROW:41j, -U.GROW:U.GROW:41j].reshape(2, -1).T
        g = g[np.linalg.norm(g, axis=1) <= U.GROW]
        nearest = np.linalg.norm(g[:, None, :] - off[None], axis=2).min(1)
        self.assertLess(nearest.max(), .0125*np.sqrt(2))   # every 2.5 cm costmap cell in the disc gets a point

    def test_an_unmapped_cluster_is_grown_and_the_walls_are_not(self):
        pts = U.grown(np.r_[self.wall, self.pet], self.T, self.m, self.field)
        self.assertEqual(len(pts), 2*len(U.disc_offsets()))      # the 3 returns 1 cm apart thin to the run's ends
        d = np.linalg.norm(pts[:, None, :] - self.pet[None], axis=2).min(1)
        self.assertLessEqual(d.max(), U.GROW + 1e-9)
        self.assertTrue((np.linalg.norm(pts - self.pet[1], axis=1) > U.GROW - .005).any())   # reaches out ~GROW

    def test_single_returns_and_far_returns_are_left_out(self):
        stray = np.array([[.3, .4]])
        far = self.pet + (1.2, 0.)                         # 1.68 m: beyond MAX_RANGE
        self.assertEqual(len(U.grown(np.r_[stray, far], self.T, self.m, self.field)), 0)
        self.assertEqual(len(U.grown(np.zeros((0, 2)), self.T, self.m, self.field)), 0)

    def test_a_wall_a_few_cm_off_its_map_place_is_still_the_map(self):
        """AMCL a few cm off: wall returns up to SLACK from the mapped wall are not grown (cells are 2.5 cm, so
        4 cm off can read 5-7.5 cm)."""
        moved = self.wall - (.04, 0.)
        self.assertEqual(len(U.grown(moved, self.T, self.m, self.field)), 0)

    def test_the_planner_then_keeps_the_base_off_the_pet(self):
        """A path 12.5 cm beside the PET (it passed the 0.12 m BT octagon, 2026-12-10 21:40) now crosses the grown
        disc, and Nav2's inscribed band (0.135 m) round it keeps the base centre GROW + 0.135 m off (0.195 m with
        6 cm since 2026-12-13; turning in place there its rear corners, sweeping 0.26 m, can still touch it)."""
        pts = self.T.point(U.grown(self.pet, self.T, self.m, self.field))
        pet = self.T.point(self.pet[1])
        beside = np.c_[np.linspace(pet[0] - .3, pet[0] + .3, 61), np.full(61, pet[1] + .125)]
        self.assertLess(np.linalg.norm(beside[:, None, :] - pts[None], axis=2).min(), .12)    # octagon hits it
        self.assertGreaterEqual(U.GROW + .135, .125 + .06)     # the base front stays off the PET

    def test_thinning_keeps_the_reach_of_a_dense_run(self):
        """Returns 5 mm apart along 20 cm thin to >= THIN apart with both ends kept; the union of the grown discs
        loses under 1 mm at its edge."""
        run = np.c_[np.full(41, .5), np.linspace(-.1, .1, 41)]
        kept = U.thinned(run)
        self.assertLess(len(kept), 15)
        self.assertTrue(np.allclose(kept[[0, -1]], run[[0, -1]]))
        self.assertGreaterEqual(np.hypot(*np.diff(kept[:-1], axis=0).T).min(), U.THIN - 1e-9)
        g = np.mgrid[.25:.75:101j, -.35:.35:141j].reshape(2, -1).T
        near = np.linalg.norm(g[:, None] - run[None], axis=2).min(1) <= U.GROW - .001
        self.assertTrue((np.linalg.norm(g[near][:, None] - kept[None], axis=2).min(1) <= U.GROW).all())
        two = np.r_[run[:5], run[:5] + (.3, 0.)]                     # two runs: each keeps its own ends
        self.assertEqual(len(U.thinned(two)), 4)


@unittest.skipUnless(importlib.util.find_spec('launch') and importlib.util.find_spec('nav2_common'),
                     'ROS 2 launch not on the path')
class Launch(unittest.TestCase):
    def test_mission_profile_adds_the_grown_returns_to_both_costmaps(self):
        import yaml
        from ament_index_python.packages import get_package_share_directory
        spec = importlib.util.spec_from_file_location('fnl', Path(__file__).with_name('filtered_navigation.launch.py'))
        fnl = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(fnl)
        source = Path(get_package_share_directory('turtlebot3_manipulation_bringup'))/'config/nav2.yaml'
        params = yaml.safe_load(fnl.mission_profile(source, 'mppi', zones=False).read_text())
        for name, layer in (('local_costmap', 'voxel_layer'), ('global_costmap', 'obstacle_layer')):
            lay = params[name][name]['ros__parameters'][layer]
            self.assertEqual(lay['observation_sources'].split(), ['scan', 'unmapped'])
            self.assertEqual(lay['unmapped']['topic'], '/unmapped_cloud')
            self.assertFalse(lay['unmapped']['clearing'])


if __name__ == '__main__':
    unittest.main()
