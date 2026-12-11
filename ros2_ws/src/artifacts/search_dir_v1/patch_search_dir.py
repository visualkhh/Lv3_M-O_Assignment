"""SEARCH-DIR-01: 찾기 회전 방향(--search-dir left|right, 기본 left = 지금 동작) — search_spin.py
   auto_teach.py: --search-dir random|left|right(기본 random, 회차마다 무작위) — 사용자 12-11 "둘다 랜덤으로"."""
import sys
from pathlib import Path

def rep(s, a, b):
    assert s.count(a) == 1, a[:80]
    return s.replace(a, b, 1)

def patch_ss(s):
    s = rep(s, "    ap.add_argument('--search-turn-deg',",
            "    ap.add_argument('--search-dir', choices=['left', 'right'], default='left',\n"
            "                    help='SEARCH-DIR-01: 찾기 회전 방향(left=반시계 +wz, 지금까지 동작). 자동 교사가 회차마다 무작위로 넘김')\n"
            "    ap.add_argument('--search-turn-deg',")
    s = rep(s, '        """제자리에서 계속 왼쪽으로 돌며 매 장 확인',
               '        """제자리에서 계속 --search-dir 쪽(기본 왼쪽)으로 돌며 매 장 확인')
    s = rep(s, "            print(f'[{kind}] {rnd + 1}바퀴째: 계속 돌며 찾기({a.search_wz} rad/s)', flush=True)",
               "            sdir = getattr(a, 'search_dir', 'left'); sgn = 1.0 if sdir == 'left' else -1.0   # SEARCH-DIR-01(옛 호출·가짜 a는 left)\n"
               "            print(f'[{kind}] {rnd + 1}바퀴째: 계속 돌며 찾기({sgn * a.search_wz:+} rad/s, {sdir})', flush=True)")
    s = rep(s, "                guard_turn(math.degrees(turn - tr.done()), tr.done())\n                send(0, a.search_wz)",
               "                guard_turn(math.degrees(sgn * turn - tr.done()), tr.done())\n                send(0, sgn * a.search_wz)")
    s = rep(s, "odom_turn_deg=round(math.degrees(tr.done()), 1), target_deg=a.search_turn_deg,",
               "odom_turn_deg=round(math.degrees(tr.done()), 1), target_deg=a.search_turn_deg, search_dir=getattr(a, 'search_dir', 'left'),")
    return s

def patch_at(s):
    s = rep(s, "    rng = random.Random(seed)\n",
               "    rng = random.Random(seed)\n    SDIR_RNG = random.Random(seed ^ 0x5D1)   # SEARCH-DIR-01: 찾기 방향 전용(기존 rng 순서 그대로)\n")
    s = rep(s, "    ap.add_argument('--turn-max',",
            "    ap.add_argument('--search-dir', default='random', choices=['random', 'left', 'right'],\n"
            "                    help='SEARCH-DIR-01(사용자 12-11 \"둘다 랜덤으로\"): 찾기 회전 방향. random이면 회차마다 무작위(출발 회전 부호와 따로)')\n"
            "    ap.add_argument('--turn-max',")
    s = rep(s, "        pick_args = ['--pick', '--item', a.item, '--orientation', 'standing', '--rounds', '1'] + common + yolo_args\n",
               "        sdir = a.search_dir if a.search_dir != 'random' else SDIR_RNG.choice(('left', 'right'))   # SEARCH-DIR-01: 따로 난수(기존 뒤로·회전 순서 그대로)\n"
               "        dir_args = ['--search-dir', sdir]\n"
               "        pick_args = ['--pick', '--item', a.item, '--orientation', 'standing', '--rounds', '1'] + common + yolo_args + dir_args\n")
    s = rep(s, "        lpick_args = ['--pick', '--item', a.item, '--orientation', 'lying', '--shape', 'measured', '--rounds', '1'] + common + yolo_args",
               "        lpick_args = ['--pick', '--item', a.item, '--orientation', 'lying', '--shape', 'measured', '--rounds', '1'] + common + yolo_args + dir_args")
    s = rep(s, "['--item', a.item, '--orientation', 'lying', '--rounds', '1'] + common + yolo_args,",
               "['--item', a.item, '--orientation', 'lying', '--rounds', '1'] + common + yolo_args + dir_args,")
    s = rep(s, "                   guard='learn' if learn else 'freeze', ep_dir=str(ep_dir))",
               "                   guard='learn' if learn else 'freeze', ep_dir=str(ep_dir), search_dir=sdir)")
    return s

if __name__ == '__main__':
    kind, src, dst = sys.argv[1:4]
    s = Path(src).read_text()
    Path(dst).write_text(patch_ss(s) if kind == 'ss' else patch_at(s))
