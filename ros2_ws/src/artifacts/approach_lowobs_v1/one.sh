#!/bin/bash
cd ~/waffle-mpx-lyrical/artifacts/auto_teach_data
r=$(timeout 600 python3 ../approach_lowobs_v1/replay_corridor.py $1 --box rel:$2,$3,0.066,0.066,0.053 --crop 24 --min-frames 2 2>&1 | tail -1)
echo "$1 $2 $3 $r"
