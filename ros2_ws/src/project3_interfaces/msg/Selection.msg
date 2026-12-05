# VLM 대상 선택/보류 결과
# 정상: decision=SELECTED, 모호/부재: decision=DEFERRED
std_msgs/Header header

string round_id
string instruction

# SELECTED | DEFERRED
string decision

# 선택된 물품 라벨 (보류 시 빈 문자열 가능)
string target_label

# 선택된 품목 ID (can | paper | pet)
string target_item_id

# 보류/선택 사유 (모호, 부재, low_confidence 등)
string reason
float32 confidence

# 카메라 기준 3D 위치 (2D 박스만으로는 안 됨)
geometry_msgs/PoseStamped target_pose_camera

# 로봇 기준 3D 위치 (TF 변환 후)
geometry_msgs/PoseStamped target_pose_robot

# 내비게이션용 map 기준 픽업 위치
geometry_msgs/PoseStamped pickup_pose_map

# 내비게이션용 map 기준 수거함 위치
geometry_msgs/PoseStamped place_pose_map

# 선택된 품목의 목적 수거함 ID (예: can_bin)
string target_bin

# 후보 라벨 목록 (모호 판정 근거)
string[] candidate_labels
