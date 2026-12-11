#!/usr/bin/env python3
"""CONFIRM-EARLY-01: 물품 찾기 확인(item, allow_grip_zone 아님)은 같은 자리 a.confirm_need장이 맞는 순간 gather를 멈춘다.
판정 계산(near/avoid 거름·±3 cm 같은 자리·최다+가까운 순)은 그대로, 다시 재기·수거함은 10장 그대로.
사용: python3 patch_early.py <입력 search_spin.py> <출력>"""
import sys, re
src = open(sys.argv[1], encoding='utf-8').read()


def rep(old, new, cnt=1):
    global src
    assert src.count(old) == cnt, (old[:80], src.count(old))
    src = src.replace(old, new)


# 1) gather: done(out)이 참이면 멈춤
rep("    def gather(kind, n=10, timeout=8.0):\n",
    "    def gather(kind, n=10, timeout=8.0, done=None):\n")
rep("                    out.append(r[0]); last = r[1]; GATHER_C[0].append(LAST_C[0])\n",
    "                    out.append(r[0]); last = r[1]; GATHER_C[0].append(LAST_C[0])\n"
    "                    if done is not None and done(out):   # CONFIRM-EARLY-01: 판정이 이미 정해짐(같은 자리 수는 장이 늘어도 줄지 않음)\n"
    "                        break\n")
# 2) confirm: 점수 계산을 score(fr)로 묶어 gather 중에도 같은 계산으로 멈춤 판단
i0 = src.index("        fr = gather(kind)\n        per = []\n")
i1 = src.index("                    best = (key, hits)\n", i0) + len("                    best = (key, hits)\n")
blk = src[i0:i1].split('\n', 1)[1]   # 'per = []'부터 best = (key, hits)까지
body = ''.join(('    ' + l if l.strip() else l) for l in blk.splitlines(True))
new = ("        def score(fr):   # CONFIRM-EARLY-01: 아래 판정과 gather 조기 종료가 같은 계산을 씀\n"
       + body +
       "            return best\n"
       "        early = kind == 'item' and not allow_grip_zone   # CONFIRM-EARLY-01: 물품 찾기 확인만(다시 재기·수거함은 10장 그대로)\n"
       "        fr = gather(kind, done=(lambda out: (lambda b: b is not None and b[0][0] >= a.confirm_need)(score(out))) if early else None)\n"
       "        best = score(fr)\n")
src = src[:i0] + new + src[i1:]
rep("                   near=None if near is None else [round(near[0], 3), round(near[1], 3)], grip_zone=allow_grip_zone)\n",
    "                   near=None if near is None else [round(near[0], 3), round(near[1], 3)], grip_zone=allow_grip_zone, early=early)\n")
assert "per.append(cs)" in src and src.count("def score(fr):") == 1
open(sys.argv[2], 'w', encoding='utf-8').write(src)
print('ok')
