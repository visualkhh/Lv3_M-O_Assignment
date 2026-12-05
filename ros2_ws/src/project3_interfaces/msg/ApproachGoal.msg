# 접근 목표 (Nav2 미사용, LiDAR + 손목 카메라 제어용)
std_msgs/Header header

string round_id

# pick: 분리수거 대상에게 접근 (카메라 트래킹 + IK 가능 거리까지)
# place: 수거함 접근 (LiDAR/오도메트리)
string phase

string item_id

# map 기준 목표 위치
geometry_msgs/PoseStamped target_pose
