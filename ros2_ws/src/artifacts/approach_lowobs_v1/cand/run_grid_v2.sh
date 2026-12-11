#!/bin/bash
# v2(12-11): 회전 뒤 장만(실제 코드와 같음). 상자 없음 6 + 상자 격자(s × l, l + = 왼쪽) + 대상 물품 제외. 4개 병렬.
source ~/waffle-mpx-lyrical/tools/lyrical_env.bash >/dev/null 2>&1
SS=$(readlink -f ${1:-search_spin_lowobs_on_4cf28a62.py}); OUT=$(readlink -f ${2:-grid_out_v2.jsonl})
cd ~/waffle-mpx-lyrical/artifacts/auto_teach_data
EPS="20261210T205910/ep_001/approach run_1210/ep_190911/approach run_1210/ep_194610/approach run_1210/ep_202247/approach run_1210/ep_211023/approach run_1210/ep_222416/approach"
R=../approach_lowobs_v1/cand/replay_cand_v2.py
J=$(mktemp)
for e in $EPS; do echo "nobox|$e|"; done > $J
for e in $EPS; do for s in 0.15 0.20 0.25 0.30 0.35 0.40 0.50; do for l in -0.12 -0.06 0.0 0.06 0.12; do echo "box|$e|--box rel:$s,$l,0.066,0.066,0.053"; done; done; done >> $J
for e in $EPS; do for sx in 0.30 0.20; do echo "item|$e|--stop-x $sx"; echo "item0|$e|--stop-x $sx --item-r 0.0"; done; done >> $J
cat $J | xargs -P 4 -d '\n' -I{} bash -c 'IFS="|" read k e o <<< "{}"; r=$(python3 '"$R $SS"' $e $o 2>/dev/null | tail -1); echo "{\"kind\":\"$k\",${r:1}"' > $OUT
rm -f $J; wc -l $OUT
