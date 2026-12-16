"""Start Cartographer's localization trajectory at a given pose in the saved map, then exit.

Cartographer's own command line cannot set a start pose, so localization.launch.py starts it
without a trajectory and this node requests one. It never commands the robot.

Parameters:
  configuration_directory, configuration_basename (str): Cartographer Lua config
  initial_x, initial_y (float, m), initial_yaw (float, rad): robot pose in the saved map
"""

import math
import sys

from cartographer_ros_msgs.srv import StartTrajectory
import rclpy
from rclpy.node import Node


def main(args=None):
    rclpy.init(args=args)
    node = Node('start_localization')
    log = node.get_logger()

    request = StartTrajectory.Request()
    request.configuration_directory = node.declare_parameter('configuration_directory', '').value
    request.configuration_basename = node.declare_parameter('configuration_basename', '').value
    x = node.declare_parameter('initial_x', 0.0).value
    y = node.declare_parameter('initial_y', 0.0).value
    yaw = node.declare_parameter('initial_yaw', 0.0).value
    request.use_initial_pose = True
    request.initial_pose.position.x = x
    request.initial_pose.position.y = y
    request.initial_pose.orientation.z = math.sin(yaw / 2.0)
    request.initial_pose.orientation.w = math.cos(yaw / 2.0)
    request.relative_to_trajectory_id = 0  # the saved map

    ok = False
    try:
        client = node.create_client(StartTrajectory, 'start_trajectory')
        if not client.wait_for_service(timeout_sec=30.0):
            log.error('Cartographer service start_trajectory not available after 30 s')
        else:
            future = client.call_async(request)
            rclpy.spin_until_future_complete(node, future, timeout_sec=30.0)
            response = future.result()
            if response is None:
                log.error('No answer from start_trajectory')
            elif response.status.code != 0:
                log.error(f'start_trajectory failed: {response.status.message}')
            else:
                ok = True
                log.info(f'Localizing from x={x:.2f} y={y:.2f} yaw={yaw:.2f} rad in the saved map')
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
