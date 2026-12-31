"""Does the v9 student use the instruction? Keep the image and the joint state, change only the sentence.

  python tools/instruction_swap.py ~/waffle_mpx/learning_runs/p3-student-v9.pt ~/waffle_mpx/learning_runs/p3-student-v9-eval swap.json

Frames come from a finished student test (two per trial: 0.5 s after the start, and the first frame in which the arm goes
down). Each frame gets the correct sentence, one without the pose word, one with the other pose, one with another item,
both changed, an unrelated sentence, and - as a yardstick - the correct sentence with another trial's image. Printed: how
often the chosen mode follows the image or the sentence, and the median change of the output against the correct sentence.
"""
import argparse
import json
import math
from pathlib import Path
import statistics
import sys

import numpy as np
from PIL import Image

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT/'learning'), str(ROOT/'sim'), str(Path.home()/'waffle_mpx/src/learning')]
import floor_grasp as F   # noqa: E402
from train_chunk import recompress   # noqa: E402
from train_v8 import load_policy   # noqa: E402

ITEM = {'can_slim': '캔', 'pet_bottle': '페트병', 'paper_pack': '종이팩'}
POSE = {'upright': '세워진', 'lying': '누워 있는'}
NAMES = list(ITEM)


def say(item, pose):
    return f"{POSE[pose] + ' ' if pose else ''}{ITEM[item]}을 집어 들어 올려"


def frames_of(folder):
    out = []
    for path in sorted(folder.glob('*/*/episode.json')):
        teacher = json.loads(path.read_text())['teacher']
        rows = [json.loads(line) for line in (path.parent/'frames.jsonl').open()]
        rows = [r for r in rows if r['phase'] == 'student']
        down = next((i for i, r in enumerate(rows) if r['state'][3] > rows[0]['state'][3] + .10), None)
        for moment, i in (('drive', 5), ('descent', down)):
            if i is not None and i < len(rows):
                out.append(dict(seed=teacher['seed'], item=teacher['item'], pose=teacher['settled_pose'], moment=moment,
                                image=str(path.parent/rows[i]['image']), state=rows[i]['state']))
    return out


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('policy', type=Path); p.add_argument('evaluation', type=Path); p.add_argument('output', type=Path)
    p.add_argument('--limit', type=int, help='First N frames only')
    args = p.parse_args()
    policy = load_policy(str(args.policy), 'cuda')
    frames = frames_of(args.evaluation)[:args.limit]

    def run(image, text, state):
        chunk = np.asarray(policy.predict(recompress(Image.open(image).convert('RGB'), policy.jpeg_quality), text, state, 0.))
        (_, z), pitch = F.fk(np.asarray(chunk[-1][2:6], float))
        return dict(turn=math.degrees(chunk[:, 1].mean()), joint1=math.degrees(chunk[-1][2]), z=(z + F.SHOULDER_Z)*1000,
                    pitch=math.degrees(pitch), mode=[policy.last_mode['item'], policy.last_mode['pose']])

    rows = []
    for n, f in enumerate(frames):
        item, pose = f['item'], f['pose']
        other = 'lying' if pose == 'upright' else 'upright'
        swap = NAMES[(NAMES.index(item) + 1 + n//2 % 2) % 3]
        same = [g for g in frames if g['moment'] == f['moment'] and g['item'] != item]
        pool = [g for g in same if (g['item'], g['pose']) == (swap, other)] or same
        cases = dict(correct=(item, pose), no_pose=(item, None), pose=(item, other), item=(swap, pose), both=(swap, other))
        for case, said in cases.items():
            rows.append(dict(f, case=case, said=[said[0], said[1] or pose], shown=[item, pose], **run(f['image'], say(*said), f['state'])))
        rows.append(dict(f, case='unrelated', said=None, shown=[item, pose], **run(f['image'], '오늘 날씨가 참 좋네', f['state'])))
        if pool:
            g = pool[n % len(pool)]
            rows.append(dict(f, case='image', said=[item, pose], shown=[g['item'], g['pose']], **run(g['image'], say(item, pose), f['state'])))
    args.output.write_text(json.dumps(rows, ensure_ascii=False))
    key = lambda r: (r['seed'], r['item'], r['moment'])
    base = {key(r): r for r in rows if r['case'] == 'correct'}
    for moment in ('drive', 'descent'):
        for case in dict.fromkeys(r['case'] for r in rows):
            group = [r for r in rows if r['case'] == case and r['moment'] == moment]
            if group:
                change = {k: statistics.median(abs(r[k] - base[key(r)][k]) for r in group) for k in ('z', 'pitch', 'joint1', 'turn')}
                print(f"{moment:8s}{case:10s} n {len(group):3d}  mode = image {sum(r['mode'] == r['shown'] for r in group):3d}, "
                      f"= sentence {sum(r['mode'] == r['said'] for r in group):3d}   tip z {change['z']:5.1f} mm, pitch {change['pitch']:4.1f} deg, "
                      f"joint1 {change['joint1']:4.2f} deg, turn {change['turn']:4.2f} deg/s")


if __name__ == '__main__':
    main()
