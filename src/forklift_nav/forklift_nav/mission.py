"""One command: pick a pallet from one bay and drop it in another, using the Nav2 docking server.

Needs sim.launch.py, nav.launch.py, forklift_nav docking.launch.py and forklift_vision
dock.launch.py running.

    ros2 run forklift_nav mission PICK_ID DROP_ID
    ros2 run forklift_nav mission 0 1        # take the pallet from bay_0, put it in bay_1

A bay is a dock named bay_<ID> in config/docking.yaml (its ArUco marker id is <ID>); this node
holds no bay positions. Steps:
  DockRobot bay_<pick>  (Nav2 to the staging pose, vision approach)  -> lift the pallet
  UndockRobot           (reverse out to the staging pose)
  DockRobot bay_<drop>                                               -> lower the pallet
  UndockRobot
"""
import sys
import time

import rclpy
from opennav_docking_msgs.action import DockRobot, UndockRobot
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
from rclpy.action import ActionClient
from rclpy.node import Node
from std_msgs.msg import String

DOCK_TYPE = 'forklift_bay'     # dock plugin name in config/docking.yaml
FORK_TIMEOUT_S = 30.0


class Mission(Node):
    def __init__(self):
        super().__init__('mission')
        self.dock_client = ActionClient(self, DockRobot, 'dock_robot')
        self.undock_client = ActionClient(self, UndockRobot, 'undock_robot')
        self.cmd_pub = self.create_publisher(String, '/dock/command', 10)
        self.create_subscription(String, '/dock/state', self._on_state, 10)
        self.param_client = self.create_client(SetParameters, '/aruco_detector/set_parameters')
        self.fork_state = 'unknown'

    def _on_state(self, msg):
        self.fork_state = msg.data

    def wait_for_servers(self):
        for name, client in (('dock_robot', self.dock_client), ('undock_robot', self.undock_client)):
            self.get_logger().info(f'waiting for the {name} action (docking.launch.py)...')
            if not client.wait_for_server(timeout_sec=30.0):
                self.get_logger().error(f'{name} action not available')
                return False
        return True

    def look_for_marker(self, marker_id):
        """Tell the detector to ignore every marker except the target bay's."""
        if not self.param_client.wait_for_service(timeout_sec=3.0):
            self.get_logger().warn('aruco_detector not found, it will accept any marker id')
            return
        param = Parameter(name='target_id',
                          value=ParameterValue(type=ParameterType.PARAMETER_INTEGER,
                                               integer_value=int(marker_id)))
        future = self.param_client.call_async(SetParameters.Request(parameters=[param]))
        rclpy.spin_until_future_complete(self, future, timeout_sec=3.0)

    def send(self, client, goal, label):
        future = client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, future)
        handle = future.result()
        if handle is None or not handle.accepted:
            self.get_logger().error(f'{label}: goal rejected')
            return None
        result_future = handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future)
        return result_future.result().result

    def dock(self, bay):
        dock_id = f'bay_{bay}'
        self.look_for_marker(bay)
        self.get_logger().info(f'docking at {dock_id}')
        goal = DockRobot.Goal()
        goal.use_dock_id = True
        goal.dock_id = dock_id
        goal.navigate_to_staging_pose = True
        result = self.send(self.dock_client, goal, f'dock {dock_id}')
        if result is None or not result.success:
            code = None if result is None else result.error_code
            self.get_logger().error(f'docking at {dock_id} failed (error code {code})')
            return False
        return True

    def undock(self):
        self.get_logger().info('undocking')
        goal = UndockRobot.Goal()
        goal.dock_type = DOCK_TYPE
        result = self.send(self.undock_client, goal, 'undock')
        if result is None or not result.success:
            code = None if result is None else result.error_code
            self.get_logger().error(f'undocking failed (error code {code})')
            return False
        return True

    def fork(self, command):
        """lift or lower through the forklift_vision docking node; wait until it reports done."""
        self.get_logger().info(f'fork: {command}')
        self.fork_state = 'unknown'
        for _ in range(5):      # repeat so the command is not lost while discovery finishes
            self.cmd_pub.publish(String(data=command))
            rclpy.spin_once(self, timeout_sec=0.1)
        start = time.time()
        while time.time() - start < FORK_TIMEOUT_S:
            rclpy.spin_once(self, timeout_sec=0.2)
            if self.fork_state == 'done':
                return True
            if self.fork_state.startswith('failed'):
                break
        self.get_logger().error(f'fork {command} did not finish ({self.fork_state})')
        return False

    def run(self, pick, drop):
        if not self.wait_for_servers():
            return 1
        steps = [
            ('dock at pick bay', lambda: self.dock(pick)),
            ('lift', lambda: self.fork('lift')),
            ('undock from pick bay', self.undock),
            ('dock at drop bay', lambda: self.dock(drop)),
            ('lower', lambda: self.fork('lower')),
            ('undock from drop bay', self.undock),
        ]
        for name, step in steps:
            if not step():
                self.get_logger().error(f'mission stopped at: {name}')
                return 1
        self.get_logger().info(f'mission complete: bay_{pick} -> bay_{drop}')
        return 0


def main():
    args = [a for a in sys.argv[1:] if not a.startswith('--ros-args')]
    try:
        pick, drop = int(args[0]), int(args[1])
    except (IndexError, ValueError):
        print('usage: ros2 run forklift_nav mission PICK_ID DROP_ID')
        sys.exit(2)
    if pick == drop:
        print('pick id and drop id must be different')
        sys.exit(2)

    rclpy.init()
    node = Mission()
    code = node.run(pick, drop)
    node.destroy_node()
    rclpy.shutdown()
    sys.exit(code)


if __name__ == '__main__':
    main()
