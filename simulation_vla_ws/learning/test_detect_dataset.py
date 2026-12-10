"""Offline checks for detect_dataset.py.  python3 -m pytest -q learning/test_detect_dataset.py"""
import json
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

import cv2
import numpy as np

import detect_dataset as D


class ClassName(unittest.TestCase):
    def test_classes(self):
        obj = lambda item, cond, pose: dict(item=item, condition=cond, pose=pose)
        self.assertEqual(D.class_name(obj('can_slim', 'intact', 'upright')), 'can_upright')
        self.assertEqual(D.class_name(obj('can_slim', 'crushed_2', 'lying')), 'can_crushed_lying')
        self.assertEqual(D.class_name(obj('paper_pack', 'crushed_1', 'upright')), 'pack_crushed_upright')
        self.assertEqual(D.class_name(obj('pet_bottle', 'intact', 'lying')), 'pet_lying')
        self.assertEqual(D.class_name(obj('paper_pack', 'dented_1', 'lying')), 'pack_lying')
        self.assertEqual(D.class_name(obj('paper_pack', 'dented_1', 'lying'), 'crushed'), 'pack_crushed_lying')
        self.assertIsNone(D.class_name(obj('can_slim', 'dented_2', 'lying'), 'drop'))
        for c in ('intact', 'crushed_1'):
            for item in D.ITEM_SHORT:
                for pose in ('upright', 'lying'):
                    self.assertIn(D.class_name(obj(item, c, pose)), D.CLASSES)


class Polygon(unittest.TestCase):
    def test_box(self):
        m = np.zeros((60, 80), bool)
        m[10:30, 20:50] = True
        p = D.polygon(m, 10)
        self.assertEqual((p[:, 0].min(), p[:, 0].max(), p[:, 1].min(), p[:, 1].max()), (20, 49, 10, 29))

    def test_split_by_finger(self):
        # Two pieces left and right of a finger: one outline covering both.
        m = np.zeros((60, 80), bool)
        m[10:40, 10:30] = True
        m[10:40, 36:60] = True
        p = D.polygon(m, 10)
        self.assertEqual((p[:, 0].min(), p[:, 0].max()), (10, 59))
        filled = np.zeros((60, 80), np.uint8)
        cv2.fillPoly(filled, [p.astype(np.int32)], 1)
        self.assertGreater((filled.astype(bool) & m).sum() / m.sum(), .95)

    def test_small(self):
        m = np.zeros((60, 80), bool)
        m[5:8, 5:8] = True
        self.assertIsNone(D.polygon(m, 80))


class EndToEnd(unittest.TestCase):
    def test_trial(self):
        with tempfile.TemporaryDirectory() as tmp:
            tmp = Path(tmp)
            rows = []
            for seed in (1, 2):
                trial = tmp/'run'/'demos'/f'seed{seed:05d}-can_slim-upright'
                trial.mkdir(parents=True)
                (trial/'episode.json').write_text(json.dumps(dict(teacher=dict(seed=seed))))
                rows = []
                for k in range(4):
                    cv2.imwrite(str(trial/f'{k:07d}.jpg'), np.zeros((36, 64, 3), np.uint8))
                    mask = np.zeros((36, 64), np.uint8)
                    mask[5:25, 10:20] = 1
                    mask[20:30, 30:60] = 3
                    cv2.imwrite(str(trial/f'{k:07d}_seg.png'), mask)
                    objects = [dict(item='can_slim', id=1, area=200, condition='crushed_1', pose='upright', held=False),
                               dict(item='paper_pack', id=3, area=300, condition='intact', pose='lying', held=k == 3)]
                    rows.append(dict(image=f'{k:07d}.jpg', seg=dict(mask=f'{k:07d}_seg.png', objects=objects)))
                (trial/'frames.jsonl').write_text(''.join(json.dumps(r) + '\n' for r in rows))
            out = tmp/'ds'
            subprocess.run([sys.executable, str(Path(D.__file__)), str(tmp/'run'), '--out', str(out), '--every', '1',
                            '--min-area', '50', '--val', '.5'], check=True, capture_output=True)
            summary = json.loads((out/'summary.json').read_text())
            self.assertEqual(summary['frames'], {'train': 3, 'val': 3})      # held frame left out
            labels = sorted((out/'labels'/'train').glob('*.txt'))
            first = labels[0].read_text().splitlines()
            self.assertEqual(sorted(int(l.split()[0]) for l in first),
                             [D.CLASSES.index('can_crushed_upright'), D.CLASSES.index('pack_lying')])
            self.assertIn('names:', (out/'data.yaml').read_text())

    def test_pi_view(self):
        # A wrist frame with a Pi frame: both become samples, the Pi one with its own mask (400 x 300).
        with tempfile.TemporaryDirectory() as tmp:
            tmp = Path(tmp)
            trial = tmp/'run'/'demos'/'seed00001-can_slim-upright'
            trial.mkdir(parents=True)
            (trial/'episode.json').write_text(json.dumps(dict(teacher=dict(seed=1))))
            cv2.imwrite(str(trial/'0000000.jpg'), np.zeros((36, 64, 3), np.uint8))
            cv2.imwrite(str(trial/'0000000_pi.jpg'), np.zeros((30, 40, 3), np.uint8))
            m = np.zeros((36, 64), np.uint8); m[5:25, 10:30] = 1
            cv2.imwrite(str(trial/'0000000_seg.png'), m)
            m = np.zeros((30, 40), np.uint8); m[10:20, 5:15] = 1
            cv2.imwrite(str(trial/'0000000_pi_seg.png'), m)
            obj = [dict(item='can_slim', id=1, area=100, condition='intact', pose='upright', held=False)]
            row = dict(image='0000000.jpg', pi='0000000_pi.jpg', seg=dict(mask='0000000_seg.png', objects=obj),
                       seg_pi=dict(mask='0000000_pi_seg.png', objects=obj))
            (trial/'frames.jsonl').write_text(json.dumps(row) + '\n')
            for extra, frames in (([], 2), (['--no-pi'], 1)):
                out = tmp/f'ds{len(extra)}'
                subprocess.run([sys.executable, str(Path(D.__file__)), str(tmp/'run'), '--out', str(out), '--every', '1',
                                '--min-area', '20', '--val', '0', *extra], check=True, capture_output=True)
                self.assertEqual(json.loads((out/'summary.json').read_text())['frames']['train'], frames)


class Real(unittest.TestCase):
    def test_tail_split_and_repeat(self):
        # 10 moments (wrist + Pi each): the last 2 go to val together, train frames are linked 3 times.
        with tempfile.TemporaryDirectory() as tmp:
            tmp = Path(tmp)
            real = tmp/'real'/'20261209-000000-can_lying'
            (real/'images').mkdir(parents=True)
            (real/'labels').mkdir()
            for k in range(10):
                for stem in (f'{k:06d}', f'{k:06d}_pi'):
                    cv2.imwrite(str(real/'images'/f'{stem}.jpg'), np.zeros((30, 40, 3), np.uint8))
                    (real/'labels'/f'{stem}.txt').write_text('1 0.1 0.1 0.5 0.1 0.5 0.5\n')
            (tmp/'sim').mkdir()
            out = tmp/'ds'
            subprocess.run([sys.executable, str(Path(D.__file__)), str(tmp/'sim'), '--out', str(out), '--real', str(real),
                            '--real-val', '.2', '--real-repeat', '3'], check=True, capture_output=True)
            summary = json.loads((out/'summary.json').read_text())
            self.assertEqual(summary['frames'], {'train': 8*2*3, 'val': 2*2})
            val = sorted(p.stem for p in (out/'images'/'val').glob('*.jpg'))
            self.assertEqual([v.split('-')[-1] for v in val], ['000008', '000008_pi', '000009', '000009_pi'])
            listed = (out/'val_real.txt').read_text().split()
            self.assertEqual(len(listed), 4)
            self.assertTrue(all((out/p).exists() for p in listed))
            self.assertIn('val: val_real.txt', (out/'data_real.yaml').read_text())


if __name__ == '__main__':
    unittest.main()
