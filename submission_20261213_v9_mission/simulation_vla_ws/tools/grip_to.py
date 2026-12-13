"""그리퍼를 한 값으로 보낸다: python3 tools/grip_to.py <gripper_left_joint m> (예: 0.019 열림, -0.0055 닫힘 하한).
follow_joint_trajectory 액션 결과와 1.5 s 뒤 관절값을 출력한다. 12-09 그리퍼 간격 측정 때 썼다."""
import sys, time, rclpy
from rclpy.action import ActionClient
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint
from builtin_interfaces.msg import Duration
from sensor_msgs.msg import JointState
target = float(sys.argv[1])
rclpy.init(); n = rclpy.create_node('grip_to'); js = {}
n.create_subscription(JointState, '/joint_states', lambda m: js.update(zip(m.name, m.position)), 10)
c = ActionClient(n, FollowJointTrajectory, '/gripper_controller/follow_joint_trajectory')
if not c.wait_for_server(10): sys.exit('no gripper action')
g = FollowJointTrajectory.Goal(); g.trajectory.joint_names = ['gripper_left_joint']
g.trajectory.points = [JointTrajectoryPoint(positions=[target], time_from_start=Duration(sec=2))]
f = c.send_goal_async(g); rclpy.spin_until_future_complete(n, f, timeout_sec=5)
h = f.result(); print('accepted', h.accepted)
r = h.get_result_async(); rclpy.spin_until_future_complete(n, r, timeout_sec=8)
print('result error_code', r.result().result.error_code if r.result() else 'timeout')
end = time.time() + 1.5
while time.time() < end: rclpy.spin_once(n, timeout_sec=.1)
print('gripper_left_joint now', js.get('gripper_left_joint'))
