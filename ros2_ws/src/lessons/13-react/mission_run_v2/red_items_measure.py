import json, sys, collections
import numpy as np, cv2
sys.path.insert(0, 'artifacts/final_search_spin_1211')
# search_spin red_frac 그대로(05dfc64d 235~243행)
def red_frac(rgb, roi):
    x, y, w, h = (int(v) for v in roi)
    s = rgb[max(0, y):y + h, max(0, x):x + w]
    if s.size == 0:
        return 0.0
    hsv = cv2.cvtColor(np.ascontiguousarray(s), cv2.COLOR_RGB2HSV)
    m = ((hsv[..., 0] <= 10) | (hsv[..., 0] >= 170)) & (hsv[..., 1] >= 100) & (hsv[..., 2] >= 50)
    return float(m.mean())
idx, base = sys.argv[1], sys.argv[2]
R = collections.defaultdict(list)
for l in open(idx):
    d = json.loads(l)
    if d.get('phase') != 'orbit' or d.get('occluded'):
        continue
    box = d.get('box_rev') or d.get('box')
    if not box:
        continue
    bgr = cv2.imread(f"{base}/{d['rgb']}")
    if bgr is None:
        continue
    rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
    R[(d['item'], d['orientation'])].append(red_frac(rgb, box))
out = {}
for k in sorted(R):
    v = np.array(R[k])
    out['|'.join(k)] = dict(n=len(v), min=round(v.min(), 3), p5=round(np.percentile(v, 5), 3), med=round(np.median(v), 3),
                            p95=round(np.percentile(v, 95), 3), max=round(v.max(), 3), frac_ge_08=round(float((v >= .08).mean()), 3))
    print(k, out['|'.join(k)])
json.dump(out, open(sys.argv[3], 'w'), ensure_ascii=False, indent=1)
