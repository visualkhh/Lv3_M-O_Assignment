#!/bin/bash
# 후보 search_spin 순수 함수로 재생: 상자 없음 6회차 + 가짜 누운 캔 격자 + 대상 물품 제외 스트레스
source ~/waffle-mpx-lyrical/tools/lyrical_env.bash >/dev/null 2>&1
SS=$(readlink -f ${1:-search_spin_lowobs_on_4cf28a62.py}); OUT=$(readlink -f ${2:-grid_out.jsonl})
cd ~/waffle-mpx-lyrical/artifacts/auto_teach_data; : > $OUT
EPS="20261210T205910/ep_001/approach run_1210/ep_190911/approach run_1210/ep_194610/approach run_1210/ep_202247/approach run_1210/ep_211023/approach run_1210/ep_222416/approach"
R=../approach_lowobs_v1/cand/replay_cand.py
for e in $EPS; do python3 $R $SS $e 2>/dev/null | tail -1 | sed 's/^/{"kind":"nobox",/;s/^{"kind":"nobox",{/{"kind":"nobox",/' >> $OUT; done
for e in $EPS; do for s in 0.15 0.20 0.25 0.30 0.40 0.50; do for l in -0.12 0.0 0.12; do
  python3 $R $SS $e --box rel:$s,$l,0.066,0.066,0.053 2>/dev/null | tail -1 | sed 's/^{/{"kind":"box",/' >> $OUT; done; done; done
for e in $EPS; do for sx in 0.30 0.20; do for ir in default 0.0; do
  if [ $ir = default ]; then python3 $R $SS $e --stop-x $sx 2>/dev/null | tail -1 | sed 's/^{/{"kind":"item",/' >> $OUT
  else python3 $R $SS $e --stop-x $sx --item-r 0.0 2>/dev/null | tail -1 | sed 's/^{/{"kind":"item0",/' >> $OUT; fi
done; done; done
wc -l $OUT
