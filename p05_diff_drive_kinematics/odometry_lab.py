import math
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, TransformStamped, Twist
from nav_msgs.msg import Path
from tf2_ros import TransformBroadcaster

from p05_diff_drive_kinematics.kinematics import forward, integrate, inverse


class OdometryLab(Node):
    def __init__(self):
        super().__init__('odometry_lab')
        self.declare_parameter('wheel_radius', 0.05)        # the truth
        self.declare_parameter('wheel_separation', 0.24)    # the truth
        self.declare_parameter('radius_error', 0.02)        # 0.02 = 2 % wrong
        self.declare_parameter('separation_error', 0.03)
        self.declare_parameter('auto_drive', True)          # figure of eight
        self.true_pose = (0.0, 0.0, 0.0)
        self.odom_pose = (0.0, 0.0, 0.0)
        self.cmd = Twist()
        self.t = 0.0
        self.dt = 0.05
        self.paths = {}
        for name in ('true_path', 'odom_path'):
            path = Path()
            path.header.frame_id = 'world'
            self.paths[name] = (path, self.create_publisher(Path, name, 10))
        self.tf = TransformBroadcaster(self)
        self.create_subscription(Twist, 'cmd_vel', self.on_cmd, 10)
        self.create_timer(self.dt, self.step)

    def on_cmd(self, msg):
        self.cmd = msg

    def step(self):
        value = lambda n: self.get_parameter(n).value  # noqa: E731
        if value('auto_drive'):
            v = 0.3
            w = 0.5 if math.sin(self.t * 0.25) >= 0 else -0.5
        else:
            v, w = self.cmd.linear.x, self.cmd.angular.z
        self.t += self.dt

        radius, sep = value('wheel_radius'), value('wheel_separation')
        left, right = inverse(v, w, radius, sep)                 # command the motors
        self.true_pose = integrate(
            self.true_pose, *forward(left, right, radius, sep), self.dt)
        # The robot sees the same wheel speeds but uses slightly wrong sizes
        guess_v, guess_w = forward(left, right, radius * (1 + value('radius_error')),
                                   sep * (1 + value('separation_error')))
        self.odom_pose = integrate(self.odom_pose, guess_v, guess_w, self.dt)

        self.publish('true_path', self.true_pose, 'robot_true')
        self.publish('odom_path', self.odom_pose, 'robot_odom')
        drift = math.dist(self.true_pose[:2], self.odom_pose[:2])
        self.get_logger().info(f'Drift: {drift * 100:.1f} cm', throttle_duration_sec=2.0)

    def publish(self, name, pose, frame):
        stamp = self.get_clock().now().to_msg()
        ps = PoseStamped()
        ps.header.frame_id, ps.header.stamp = 'world', stamp
        ps.pose.position.x, ps.pose.position.y = pose[0], pose[1]
        ps.pose.orientation.z = math.sin(pose[2] / 2)
        ps.pose.orientation.w = math.cos(pose[2] / 2)
        path, pub = self.paths[name]
        path.poses = (path.poses + [ps])[-2000:]
        path.header.stamp = stamp
        pub.publish(path)
        tf = TransformStamped()
        tf.header, tf.child_frame_id = ps.header, frame
        tf.transform.translation.x, tf.transform.translation.y = pose[0], pose[1]
        tf.transform.rotation = ps.pose.orientation
        self.tf.sendTransform(tf)


def main():
    rclpy.init()
    node = None
    try:
        node = OdometryLab()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
