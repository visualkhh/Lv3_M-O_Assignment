"""Item and pose recognition from one wrist D435 frame with SmolVLM2 (the VLM half of the VLM + VLA mission).

The mission planner needs, before the grasp: which item lies in the zone (can, PET bottle, paper carton -> bin
tag 30 / 31 / 32) and whether it stands or lies (-> the student's instruction). Instead of free text generation,
every candidate answer is scored by its log-likelihood after the question, so the answer is always one of the
six classes and comes with a probability.

  # score labelled images: teacher demonstrations (labels from episode.json) or files named ITEM-POSE*.jpg
  ~/IsaacLab-course/.venv/bin/python learning/identify_item.py ~/waffle_mpx/learning_runs/p3-v6check-100-109/demos
  ~/IsaacLab-course/.venv/bin/python learning/identify_item.py ~/waffle_mpx/learning_runs/real-items
(PYTHONPATH=~/waffle_mpx/.learning-deps HF_HUB_OFFLINE=1)
"""
import argparse
import json
from pathlib import Path
import sys

import numpy as np
import torch
from PIL import Image

sys.path.insert(0, str(Path.home()/'waffle_mpx/src/learning'))
from policy import MODEL, REV   # noqa: E402  (same SmolVLM2 revision as the student)

ITEMS = {'can_slim': 'an aluminum drink can', 'pet_bottle': 'a plastic bottle', 'paper_pack': 'a paper milk carton'}
POSES = {'upright': 'standing upright', 'lying': 'lying on its side'}
KOREAN = {'can_slim': '캔', 'pet_bottle': '페트병', 'paper_pack': '종이팩', 'upright': '세워진', 'lying': '누워 있는'}
BIN_TAG = {'can_slim': 30, 'pet_bottle': 31, 'paper_pack': 32}
QUESTION = ('Look at the object on the floor in front of the robot gripper. Which object is it: an aluminum drink can, '
            'a plastic bottle or a paper milk carton? Is it standing upright or lying on its side?')


class ItemIdentifier:
    def __init__(self, device='cuda'):
        from transformers import AutoModelForImageTextToText, AutoProcessor
        self.processor = AutoProcessor.from_pretrained(MODEL, revision=REV)
        self.processor.image_processor.do_image_splitting = False
        self.processor.image_processor.size = {'longest_edge': 512}
        self.dtype = torch.float16 if device == 'cuda' else torch.float32
        self.model = AutoModelForImageTextToText.from_pretrained(MODEL, revision=REV, dtype=self.dtype).to(device).eval()
        self.device = device
        self.labels = [(i, p) for i in ITEMS for p in POSES]
        self.answers = [f'It is {ITEMS[i]} {POSES[p]}.' for i, p in self.labels]

    @torch.inference_mode()
    def scores(self, image):
        """Mean log-probability of each of the six answers, in self.labels order."""
        message = [{'role': 'user', 'content': [{'type': 'image'}, {'type': 'text', 'text': QUESTION}]}]
        prompt = self.processor.apply_chat_template(message, add_generation_prompt=True, tokenize=False)
        texts = [prompt + ' ' + a for a in self.answers]
        batch = self.processor(text=texts, images=[[image.convert('RGB')]]*len(texts), return_tensors='pt', padding=True)
        prompt_len = self.processor(text=[prompt], images=[[image.convert('RGB')]], return_tensors='pt')['input_ids'].shape[1]
        batch = batch.to(self.device)
        logits = self.model(**{k: (v.to(self.dtype) if v.is_floating_point() else v) for k, v in batch.items()}).logits.float()
        ids, mask = batch['input_ids'], batch['attention_mask']
        logp = torch.log_softmax(logits[:, :-1], -1).gather(-1, ids[:, 1:, None])[..., 0]
        out = []
        for row in range(len(texts)):
            valid = mask[row, 1:].bool()
            # Padding side: the processor pads on the left or right; take the answer tokens after the prompt.
            start = (~mask[row].bool()).sum().item() if self.processor.tokenizer.padding_side == 'left' else 0
            keep = torch.zeros_like(valid)
            keep[start + prompt_len - 1:] = True
            out.append(float(logp[row][keep & valid].mean()))
        return np.array(out)

    def identify(self, image):
        s = self.scores(image)
        p = np.exp(s - s.max()); p /= p.sum()
        k = int(p.argmax())
        item, pose = self.labels[k]
        return dict(item=item, pose=pose, prob=float(p[k]), probs={f'{i}/{q}': float(v) for (i, q), v in zip(self.labels, p)},
                    instruction=f'{KOREAN[pose]} {KOREAN[item]}을 집어 들어 올려', bin_tag=BIN_TAG[item])


def labelled_images(root, phase):
    """(image, item, pose) from teacher demonstrations under root, or from files named ITEM-POSE*.jpg."""
    for episode in sorted(Path(root).glob('**/episode.json')):
        meta = json.loads(episode.read_text())
        t = meta['teacher']
        rows = [json.loads(line) for line in (episode.parent/'frames.jsonl').read_text().splitlines()]
        pick = [r for r in rows if r['phase'] == phase]
        if pick:
            yield episode.parent/pick[len(pick)//2]['image'], t['item'], t.get('settled_pose', t['pose'])
    for f in sorted(Path(root).glob('*.jpg')):
        parts = f.stem.split('-')
        if len(parts) >= 2 and parts[0] in ITEMS and parts[1] in POSES:
            yield f, parts[0], parts[1]


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('roots', nargs='+', type=Path)
    p.add_argument('--phase', default='pre', help='Teacher phase whose middle frame is scored (pre: ready pose)')
    p.add_argument('--limit', type=int, default=0)
    args = p.parse_args()
    ident = ItemIdentifier()
    rows = []
    for root in args.roots:
        for n, (path, item, pose) in enumerate(labelled_images(root, args.phase)):
            if args.limit and n >= args.limit:
                break
            with Image.open(path) as im:
                r = ident.identify(im)
            rows.append((path, item, pose, r))
            print(f"{'OK ' if (r['item'], r['pose']) == (item, pose) else 'BAD'} {item:10s} {pose:8s} -> "
                  f"{r['item']:10s} {r['pose']:8s} p={r['prob']:.2f}  {path.parent.name}/{path.name}", flush=True)
    if rows:
        both = np.mean([(r['item'], r['pose']) == (i, q) for _, i, q, r in rows])
        item = np.mean([r['item'] == i for _, i, _, r in rows])
        pose = np.mean([r['pose'] == q for _, _, q, r in rows])
        print(f'\n{len(rows)} images: item+pose {both:.0%}, item {item:.0%}, pose {pose:.0%}')


if __name__ == '__main__':
    main()
