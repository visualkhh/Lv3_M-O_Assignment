#!/usr/bin/env python3
"""llm_pick_item_test.py 명령 만들기 시험(가짜 LLM·가짜 Pi, 실물·Ollama 안 씀). python3로 실행.
L1 "콜라 찾아서 수거함에 버려" → search_spin --pick --item coke250 --orientation standing --bin --bin-max-carry 1.5
     (BIN_LOOK_RUN_COMMANDS 승인 명령과 같은 인자)
L2 "콜라 잡아" + LLM bin=true → --hold(수거함 말 없으면 넣지 않음, 12-08)
L3 목록 밖 물품·LLM 오류 → Pi 실행 0
L4 누운 물품 → --orientation lying(search_spin이 종료 7로 거부, 집기 없음)
"""
import importlib.util
import json
import re
import sys
from pathlib import Path

SRC = Path(__file__).resolve().parents[1] / 'llm_pick_item_test.py'
DOC = Path(__file__).resolve().parents[2] / 'BIN_LOOK_RUN_COMMANDS_20261210.md'
FAILS = []


def check(name, ok, info=''):
    print(('PASS ' if ok else 'FAIL ') + name, '' if ok else info)
    if not ok:
        FAILS.append(name)


def session(text, plan_or_exc):
    spec = importlib.util.spec_from_file_location('llm_under_test', SRC)
    m = importlib.util.module_from_spec(spec); spec.loader.exec_module(m)
    runs = []

    def ask(_msgs):
        if isinstance(plan_or_exc, Exception):
            raise plan_or_exc
        return json.dumps(plan_or_exc, ensure_ascii=False)
    m.ask = ask
    m.run_pi = lambda label, run: runs.append(run) or 0
    inputs = iter(['q'])
    m.input = lambda _p='': next(inputs)
    old = sys.argv
    sys.argv = ['x', text]
    try:
        import builtins
        bi = builtins.input
        builtins.input = m.input
        m.main()
    finally:
        sys.argv = old
        builtins.input = bi
    return runs


plan = dict(reply='네', action='find', item='coke250', orientation='standing', category='can', bin=True)
r1 = session('콜라 찾아서 수거함에 버려', plan)
doc_cmd = re.search(r'python3 search_spin\.py (--pick[^;\n]*)', DOC.read_text()).group(1).strip()
check('L1 수거함 말 → 명령 1개, BIN_LOOK 명령서 인자와 같음', len(r1) == 1 and r1[0].endswith('python3 search_spin.py ' + doc_cmd), (r1, doc_cmd))
r2 = session('콜라 잡아', plan)
check('L2 수거함 말 없음 → --hold, --bin 없음(V2 기록 인자는 붙음)', len(r2) == 1 and '--hold --approach-frames /dev/shm/auto_teach/run_$(date +%m%d)/ep_$(date +%H%M%S)/approach --frames-ready' in r2[0]
      and '--bin' not in r2[0], r2)
r3 = session('사과 찾아 버려', dict(plan, item='apple'))
r3b = session('콜라 버려', ValueError('LLM 꺼짐'))
check('L3 목록 밖·LLM 오류 → Pi 실행 0', r3 == [] and r3b == [], (r3, r3b))
r4 = session('누운 콜라 수거함에 넣어', dict(plan, orientation='lying'))
check('L4 누운 물품 → --orientation lying(search_spin 종료 7로 거부)', len(r4) == 1 and '--orientation lying' in r4[0], r4)
print('결과:', 'ALL PASS' if not FAILS else f'FAIL {FAILS}')
sys.exit(1 if FAILS else 0)
