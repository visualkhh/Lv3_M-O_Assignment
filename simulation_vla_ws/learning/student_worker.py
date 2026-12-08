"""Student policy server for sim/project3_teacher.py --student (one JSON line in, one JSON line out).

Loads either a Project 3 chunk checkpoint (train_chunk.py) or a waffle-mpx-lyrical learning/policy.py
checkpoint (train_student.py). Input: {"rgb": path, "instruction": str, "state": [7], "time": s since the
grasp skill started}. Output: a list of 7-vectors (base twist, joint1-4, gripper), the next commands at
0.1 s spacing (a single one for policy.py checkpoints).
"""
import json
from pathlib import Path
import sys

import torch
from PIL import Image

sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(0, str(Path.home()/'waffle_mpx/src/learning'))

checkpoint = Path(sys.argv[1])
kind = torch.load(checkpoint, map_location='cpu', weights_only=False)['kind']
if kind.startswith('project3-chunk') or kind in ('project3-v8', 'project3-v9', 'project3-v10'):   # v1-v3 chunk, v8 + eye, v9 + base
    from train_v8 import load_policy
    policy = load_policy(checkpoint, 'cuda')
    from train_chunk import recompress
    predict = lambda image, obs: policy.predict(recompress(image, policy.jpeg_quality), obs['instruction'],
                                                obs['state'], obs['time']).tolist()
    if kind == 'project3-v10':   # v10 also reports its mode ("none": the named item is not in view)
        chunk_only = predict
        predict = lambda image, obs: dict(chunk=chunk_only(image, obs), mode=policy.last_mode)
else:
    from policy import Policy
    policy = Policy(checkpoint, 'cuda')
    predict = lambda image, obs: [policy.predict(image, obs['instruction'], obs['state']).tolist()]
print(json.dumps({'ready': True, 'kind': kind}), flush=True)
for line in sys.stdin:
    obs = json.loads(line)
    with Image.open(obs['rgb']) as frame:
        print(json.dumps(predict(frame, obs), allow_nan=False), flush=True)
