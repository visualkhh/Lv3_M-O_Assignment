"""R3-FIX(12-11 실물 093358): NEAR-CLOSER near_closer가 deliver 안의 지역 람다 r3를 씀 → NameError(종료 1, 운반 자세로 멈춤).
near_closer 첫 줄에 같은 r3를 둔다. 동작·판정 변화 없음. 사용: python3 patch_r3fix.py <기준 search_spin.py> <출력>"""
import sys
src = open(sys.argv[1]).read()
old = ("        본 바닥 길(plan_carry, 면제 없음)·방향 차이 ≤ 25°일 때만. 못 가면 처음 실패 그대로(→ 내려놓기 13). → (res, why).\"\"\"\n"
       "        B = BREF[0]\n")
assert src.count(old) == 1, 'near_closer 머리 못 찾음'
new = old.replace("        B = BREF[0]\n",
                  "        r3 = lambda v: [round(float(t), 3) for t in v]  # noqa: E731  R3-FIX 12-11: deliver의 지역 r3를 못 봄(NameError, 실물 093358)\n"
                  "        B = BREF[0]\n")
open(sys.argv[2], 'w').write(src.replace(old, new))
