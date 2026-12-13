#!/bin/bash
# MISSION-BAG-01 시험: 모의 도메인 78에서 5번 탭(bag_rec)만 돌려 본다. 로봇·Pi 접속 0(P3_PI는 없는 이름).
set +u
H=$(cd "$(dirname "$0")" && pwd)
T=$(mktemp -d /tmp/claude-1000/s/238130815651/scratchpad/mbag_XXXX)
REAL=/home/pa4/waffle-mpx-lyrical
mkdir -p $T/root/tools $T/root/lessons/13-react/mission_run_v2 $T/root/artifacts/llm_mission/OLD $T/root/artifacts/mission_run_v2 $T/bags $T/mark
ln -s $REAL/tools/lyrical_env.bash $T/root/tools/lyrical_env.bash
cp $H/mission_event_pub.py $H/mission_bag_health.py $H/mission_bag_throttle.py $T/root/lessons/13-react/mission_run_v2/; mkdir -p $T/root/lessons/13-react/dataset_rec_v1; cp $REAL/lessons/13-react/dataset_rec_v1/pi_health.py $T/root/lessons/13-react/dataset_rec_v1/
echo '{"old": 1}' > $T/root/artifacts/llm_mission/OLD/talk.jsonl; touch -d '1 hour ago' $T/root/artifacts/llm_mission/OLD/talk.jsonl
sed -e "s|source \$R/tools/lyrical_env.bash|source $REAL/tools/lyrical_env.bash|" -e 's/ROS_DOMAIN_ID=23/ROS_DOMAIN_ID=78/' -e 's#CYCLONEDDS_URI=file://$HOME/.config/cyclonedds/cyclonedds_rx.xml#ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST#' $H/mission_all.sh > $T/mission_all_test.sh
grep -c 'ROS_DOMAIN_ID=78' $T/mission_all_test.sh
source $REAL/tools/lyrical_env.bash >/dev/null
export ROS_DOMAIN_ID=78 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
unset CYCLONEDDS_URI
ros2 topic pub -r 5 /joint_states sensor_msgs/msg/JointState '{name: [a], position: [0.0]}' >/dev/null 2>&1 &
JS=$!
ros2 topic pub -r 30 /camera/color/image_raw/compressed sensor_msgs/msg/CompressedImage '{header: {stamp: now, frame_id: c}, format: jpeg, data: [1, 2, 3]}' >/dev/null 2>&1 &
CAM=$!
touch $T/mark/arm_ready
XDG_RUNTIME_DIR=$T/xdg; mkdir -p $T/xdg; ln -s $T/mark $T/xdg/mission_all
P3_ROOT=$T/root P3_BAG_DIR=$T/bags P3_PI=nohost.invalid XDG_RUNTIME_DIR=$T/xdg setsid bash $T/mission_all_test.sh bag_rec < /dev/null > $T/tab5.log 2>&1 &
TAB=$!
# hold_tab의 exec bash는 stdin이 /dev/null이라 바로 끝남
sleep 14
mkdir -p $T/root/artifacts/llm_mission/20261212T999999 $T/root/artifacts/mission_run_v2/20261212T999999
echo '{"user": "콜라 버려", "llm": {"action": "mission"}}' >> $T/root/artifacts/llm_mission/20261212T999999/talk.jsonl
sleep 1.5
echo '{"event": "end", "item": "coke250", "rc": 0, "report": "pick_20261212T999999.json"}' >> $T/root/artifacts/mission_run_v2/20261212T999999/mission.jsonl
printf '{"event": "summary", "half": ' >> $T/root/artifacts/mission_run_v2/20261212T999999/mission.jsonl
sleep 1.5
echo '1}' >> $T/root/artifacts/mission_run_v2/20261212T999999/mission.jsonl
sleep 2
touch $T/mark/talk_done
for i in $(seq 60); do grep -q '끝:' $T/tab5.log && break; sleep 1; done
kill $JS $CAM 2>/dev/null; sleep 1
B=$(ls -d $T/bags/mission_* | head -1)
echo "== tab5.log"; cat $T/tab5.log | tail -12
echo "== bag 폴더"; ls $B $B/records
grep -E "mission/event|mission_bag/color|Messages|Duration" $B/bag_info.txt; grep throttle $T/tab5.log
python3 - "$B" <<'PY'
import sys
from rosbag2_py import SequentialReader, StorageOptions, ConverterOptions
from rclpy.serialization import deserialize_message
from std_msgs.msg import String
import json
r=SequentialReader(); r.open(StorageOptions(uri=sys.argv[1], storage_id='mcap'), ConverterOptions('', ''))
ev=[]
while r.has_next():
    t,d,_=r.read_next()
    if t=='/mission/event': ev.append(json.loads(deserialize_message(d,String).data))
srcs=[(e['src'],e['line'].get('event') or e['line'].get('user') or e['line'].get('old')) for e in ev]
print('events',srcs)
ok = len(ev)==4 and srcs[0][0]=='bag' and ('talk','콜라 버려') in srcs and ('mission','end') in srcs and ('mission','summary') in srcs and not any(s[1]==1 and s[0]=='talk' for s in srcs)
print('RESULT', 'PASS' if ok else 'FAIL')
PY
echo "tmp $T"
