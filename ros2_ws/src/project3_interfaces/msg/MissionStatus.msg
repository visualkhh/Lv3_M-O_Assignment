# 공정 상태
std_msgs/Header header

string round_id

# IDLE | SELECT | LOCATE | NAVIGATE | MANIPULATE | VERIFY | DONE | ABORTED
string state
string detail

# 수동 개입 여부와 사유
bool manual_intervention
string manual_intervention_reason
