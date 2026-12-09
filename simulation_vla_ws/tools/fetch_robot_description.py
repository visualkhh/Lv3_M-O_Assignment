#!/usr/bin/env python3
"""Save the robot's running robot_description (robot_state_publisher parameter) to a file.

Run it ON THE ROBOT (a parameter service call over Wi-Fi from the PC times out), then copy the file back:
  scp tools/fetch_robot_description.py PI:/tmp/ && ssh PI 'source /opt/ros/<distro>/setup.bash; ROS_DOMAIN_ID=51 \\
      python3 /tmp/fetch_robot_description.py /tmp/robot_description.urdf' && scp PI:/tmp/robot_description.urdf .
"""
import sys

import rclpy
from rcl_interfaces.srv import GetParameters

out = sys.argv[1] if len(sys.argv) > 1 else 'robot_description.urdf'
rclpy.init()
node = rclpy.create_node('fetch_robot_description')
client = node.create_client(GetParameters, '/robot_state_publisher/get_parameters')
if not client.wait_for_service(timeout_sec=10.):
    sys.exit('no /robot_state_publisher')
future = client.call_async(GetParameters.Request(names=['robot_description']))
rclpy.spin_until_future_complete(node, future, timeout_sec=10.)
text = future.result().values[0].string_value
open(out, 'w').write(text)
print(f'{out}: {len(text)} chars')
