# 손목 RealSense 기반 대상 트래킹 결과 (테스트 더블 포함)
std_msgs/Header header

string round_id
string item_id

# item: 분리수거 대상, bin: 수거함
string target_kind

bool visible

# 화면 중심 기준 정규화 오차 (-1 왼쪽, +1 오른쪽)
float32 center_x_norm
# 화면 중심 기준 정규화 오차 (-1 위, +1 아래)
float32 center_y_norm

# 화면 대비 bbox 폭 (거리 추정 보조)
float32 bbox_width_norm

# 카메라에서 대상까지 거리 (m)
float32 distance_m

float32 confidence

# 그립 부위: top_neck | vertical_body
string grasp_part

# 그립 높이 (m, 로봇 기준)
float32 grasp_z_m
