# VLA 원출력 → 어댑터 검사 결과
std_msgs/Header header

string round_id
string model_name

# pick | place (어댑터가 어느 단계 명령인지)
string phase

# 입력 계약 이름
#   waffle-twist-joint-position-v1 | cartesian-position-v1
string schema

# 축 이름·단위 (7축이면 7개, Cartesian이면 3개)
string[] axis_names
string[] axis_units

# 모델이 처음 내놓은 값 (JSON 문자열 그대로)
string raw_output_json

string frame_id
string unit

# 원출력 숫자 (변환 전)
float64[] raw_values

# 검사 후 로봇 명령 (변환 후, m)
float64[] command_values

# 채택/거부
bool accepted
string reject_reason

# 실제 로봇에 전송했는지 (거부 시 false)
bool sent
