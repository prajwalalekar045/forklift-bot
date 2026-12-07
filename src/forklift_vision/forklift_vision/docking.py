"""Docking state machine: visually approach a rack marker, lift or lower the fork, back out.

Commands (std_msgs/String on /dock/command):
  pick    approach the marker, raise the forks by lift_height, reverse out
  place   approach the marker, lower the forks to the floor, reverse out
  cancel  stop and go idle
  lift / lower   move the forks only; state goes lifting|lowering -> done (used by the mission)

State (std_msgs/String on /dock/state, latched): idle | approaching | lifting | lowering |
reversing | done | failed: <reason>

Approach law (bearing only): the camera sits on the robot centre line and the marker on the
slot centre line, so steering to keep the marker centred in the image drives the forks into
the pallet opening. Camera optical frame: x right, z forward, so a marker on the right
(x > 0) needs a right turn, which is negative angular.z in ROS (counter-clockwise positive).
If the robot turns away from the marker in your setup, set angular_sign to -1.0.

Fork motion: this node ramps a std_msgs/Float64 height target on /fork/cmd_pos (fork_time seconds
for a full move); the Ignition JointPositionController plugin in the xacro tracks it with a PID.
"""
import math

import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Float64, String

IDLE, APPROACH, FORK, REVERSE = 'idle', 'approaching', 'fork', 'reversing'


class Docking(Node):
    def __init__(self):
        super().__init__('docking')
        # Distance from the camera to the marker plane when the forks are fully in.
        # = marker plane to pallet front (0.82) - insertion (0.55) + fork tip to camera (0.605)
        self.declare_parameter('dock_distance', 0.875)
        self.declare_parameter('approach_speed', 0.12)
        self.declare_parameter('k_angular', 1.2)
        self.declare_parameter('max_angular', 0.35)
        self.declare_parameter('turn_in_place_angle', 0.15)   # rad, above this only rotate
        self.declare_parameter('angular_sign', 1.0)
        self.declare_parameter('lost_timeout', 1.5)           # s without a marker detection
        self.declare_parameter('lift_height', 0.15)           # m
        self.declare_parameter('fork_time', 3.0)              # s for the fork move
        self.declare_parameter('fork_settle', 1.5)            # s to wait after the move
        self.declare_parameter('reverse_distance', 1.5)
        self.declare_parameter('reverse_speed', 0.15)
        self.declare_parameter('fork_topic', '/fork/cmd_pos')

        self.mode = None            # 'pick' or 'place'
        self.state = IDLE
        self.marker = None          # (x, z, stamp_seconds)
        self.odom_xy = None
        self.reverse_start = None
        self.fork_deadline = None
        self.fork_pos = 0.0         # last commanded fork height (the controller holds 0 at start)
        self.fork_ramp = None       # (start, target, t0, duration) while a move is in progress

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.state_pub = self.create_publisher(String, '/dock/state', latched)
        self.fork_pub = self.create_publisher(Float64, self.get_parameter('fork_topic').value, 10)
        self.create_subscription(PoseStamped, '/rack_marker/pose', self.on_marker, 10)
        self.create_subscription(Odometry, '/odom', self.on_odom, 10)
        self.create_subscription(String, '/dock/command', self.on_command, 10)
        self.create_timer(0.05, self.step)
        self.set_state(IDLE)
        self.get_logger().info('docking node ready: publish "pick" or "place" on /dock/command')

    # ---- helpers -------------------------------------------------------------------------
    def now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def set_state(self, text):
        self.state_text = text
        self.state_pub.publish(String(data=text))
        self.get_logger().info(f'state: {text}')

    def stop(self):
        self.cmd_pub.publish(Twist())

    def fail(self, reason):
        self.stop()
        self.state = IDLE
        self.set_state(f'failed: {reason}')

    def move_fork(self, height):
        t = max(float(self.get_parameter('fork_time').value), 0.1)
        now = self.now_s()
        self.fork_ramp = (self.fork_pos, float(height), now, t)
        self.fork_deadline = now + t + self.get_parameter('fork_settle').value

    def update_fork(self):
        """Publish the ramped fork target at the node rate while a move or its settle time runs."""
        if self.fork_ramp is None:
            return
        start, target, t0, dur = self.fork_ramp
        now = self.now_s()
        frac = min(1.0, max(0.0, (now - t0) / dur))
        self.fork_pos = start + (target - start) * frac
        self.fork_pub.publish(Float64(data=self.fork_pos))
        if now >= self.fork_deadline:
            self.fork_ramp = None

    # ---- subscriptions -------------------------------------------------------------------
    def on_marker(self, msg):
        self.marker = (msg.pose.position.x, msg.pose.position.z, self.now_s())

    def on_odom(self, msg):
        p = msg.pose.pose.position
        self.odom_xy = (p.x, p.y)

    def on_command(self, msg):
        cmd = msg.data.strip().lower()
        if cmd in ('pick', 'place'):
            if self.state != IDLE:
                self.get_logger().warn(f'ignoring "{cmd}", busy in state {self.state}')
                return
            self.mode = cmd
            self.state = APPROACH
            self.set_state('approaching')
        elif cmd in ('lift', 'lower'):
            if self.state != IDLE:
                self.get_logger().warn(f'ignoring "{cmd}", busy in state {self.state}')
                return
            # Fork move only. Reports 'done' on /dock/state when the fork has settled.
            self.mode = cmd
            self.state = FORK
            self.set_state('lifting' if cmd == 'lift' else 'lowering')
            self.move_fork(self.get_parameter('lift_height').value if cmd == 'lift' else 0.0)
        elif cmd == 'cancel':
            self.stop()
            self.state = IDLE
            self.set_state('idle')
        else:
            self.get_logger().warn(f'unknown command "{cmd}"')

    # ---- state machine -------------------------------------------------------------------
    def step(self):
        self.update_fork()
        if self.state == APPROACH:
            self.step_approach()
        elif self.state == FORK:
            self.step_fork()
        elif self.state == REVERSE:
            self.step_reverse()

    def step_approach(self):
        p = self.get_parameter
        if self.marker is None or self.now_s() - self.marker[2] > p('lost_timeout').value:
            self.fail('marker lost')
            return
        mx, mz, _ = self.marker
        if mz <= p('dock_distance').value:
            self.stop()
            self.state = FORK
            if self.mode == 'pick':
                self.set_state('lifting')
                self.move_fork(p('lift_height').value)
            else:
                self.set_state('lowering')
                self.move_fork(0.0)
            return
        bearing = math.atan2(mx, mz)   # > 0 when the marker is to the right of the image centre
        w = -p('angular_sign').value * p('k_angular').value * bearing
        w = max(-p('max_angular').value, min(p('max_angular').value, w))
        cmd = Twist()
        cmd.angular.z = w
        if abs(bearing) < p('turn_in_place_angle').value:
            cmd.linear.x = p('approach_speed').value
        self.cmd_pub.publish(cmd)

    def step_fork(self):
        if self.now_s() >= self.fork_deadline:
            if self.mode in ('lift', 'lower'):
                self.state = IDLE
                self.set_state('done')
                return
            if self.odom_xy is None:
                self.fail('no odometry')
                return
            self.reverse_start = self.odom_xy
            self.state = REVERSE
            self.set_state('reversing')

    def step_reverse(self):
        p = self.get_parameter
        dx = self.odom_xy[0] - self.reverse_start[0]
        dy = self.odom_xy[1] - self.reverse_start[1]
        if math.hypot(dx, dy) >= p('reverse_distance').value:
            self.stop()
            self.state = IDLE
            self.set_state('done')
            return
        cmd = Twist()
        cmd.linear.x = -p('reverse_speed').value
        self.cmd_pub.publish(cmd)


def main():
    rclpy.init()
    node = Docking()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.stop()
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
