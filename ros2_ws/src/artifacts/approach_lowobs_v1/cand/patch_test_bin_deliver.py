#!/usr/bin/env python3
"""APPROACH-LOWOBS-01: test_bin_deliver의 가짜 환경에 LOWOBS 상태 추가(lo_apply가 LOWOBS 칸을 옮김 — 운영에선 항상 있음). 사용: <입력> <출력>"""
import sys
s = open(sys.argv[1], encoding='utf-8').read()
o = "('GATHER', [False]),"
assert s.count(o) >= 1, s.count(o)   # 가짜 환경을 만드는 곳마다(지금 2곳)
s = s.replace(o, "('LOWOBS', dict(on=False, cnt={})), ('GATHER', [False]),")   # APPROACH-LOWOBS-01: lo_apply가 칸을 옮김
open(sys.argv[2], 'w', encoding='utf-8').write(s)
print('ok')
