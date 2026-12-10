"""v11 as a ruler for the twin frames (tools/twin_render.py): same trace row, inputs from the real run or the twin.

    LEARN_ENV python learning/twin_ruler.py TWIN_DIR [--model ~/waffle_mpx/learning_runs/p3-student-v11.pt]

For every twin frame (twin.json) the student runs on
  real      real wrist colour, real depth, real Pi
  twin_pi   real wrist colour, real depth, twin Pi
  twin_all  twin wrist colour, twin depth, twin Pi
with the real state, elapsed time and instruction. Printed per frame: j2 max over the chunk (arm going down:
the grasp start is about START j2 + 0.12) and the chosen mode. A twin that looks real to the model gives
twin_pi / twin_all close to real. Writes TWIN_DIR/ruler.json.
"""
import argparse
import json
import sys
from pathlib import Path

import numpy as np
from PIL import Image

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT/'learning'), str(ROOT/'sim'), str(Path.home()/'waffle_mpx/src/learning')]
import train_v11 as T  # noqa: E402

parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
parser.add_argument('twin', type=Path)
parser.add_argument('--model', type=Path, default=Path.home()/'waffle_mpx/learning_runs/p3-student-v11.pt')
parser.add_argument('--device', default='cuda')
args = parser.parse_args()

plan = json.loads((args.twin/'twin.json').read_text())
real = Path(plan['run'])/'v11'
rows = [json.loads(line) for line in open(real/'trace.jsonl')]
task = plan.get('instruction') or rows[0].get('instruction')
policy = T.V11Policy(args.model, args.device)


def depth(path):
    return np.asarray(Image.open(path), np.float32)/1000


out = []
print(f"{plan['run']}  task: {task}")
print('row    t     real j2max mode        twin_pi j2max mode        twin_all j2max mode')
for f in plan['frames']:
    row = rows[f['row']]
    stem = Path(f['image']).stem
    sources = dict(real=(real/f'{stem}.jpg', real/f'{stem}_depth.png', real/f'{stem}_pi.jpg'),
                   twin_pi=(real/f'{stem}.jpg', real/f'{stem}_depth.png', args.twin/f'{stem}_pi.jpg'),
                   twin_all=(args.twin/f'{stem}.jpg', args.twin/f'{stem}_depth.png', args.twin/f'{stem}_pi.jpg'))
    res = dict(row=f['row'])
    for name, (wrist, dep, pi) in sources.items():
        chunk = np.asarray(policy.predict(Image.open(wrist).convert('RGB'), task, np.asarray(row['state'], float),
                                          row.get('elapsed'), depth=depth(dep), pi=Image.open(pi).convert('RGB')))
        m = policy.last_mode
        res[name] = dict(j2_max=float(chunk[:, 3].max()), mode=f"{m['item']}/{m['pose']}", p=m['p'])
    out.append(res)
    print(f"{f['row']:5d} {f['time'] - plan['frames'][0]['time']:5.1f}  " + '  '.join(
        f"{res[k]['j2_max']:+.3f} {res[k]['mode']:<16s}" for k in ('real', 'twin_pi', 'twin_all')), flush=True)
(args.twin/'ruler.json').write_text(json.dumps(dict(model=str(args.model), task=task, frames=out), indent=1, ensure_ascii=False))
