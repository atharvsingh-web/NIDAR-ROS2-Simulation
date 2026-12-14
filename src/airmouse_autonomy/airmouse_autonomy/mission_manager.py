import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, PoseStamped
from nav_msgs.msg import Odometry, Path
from sensor_msgs.msg import LaserScan


class MissionManager(Node):
    def __init__(self):
        super().__init__('mission_manager')

        # Exploration waypoints covering all four quadrants
        self.waypoints = [
            (-4.5, 4.5),
            (-1.0, 4.5),
            (-1.0, 0.5),
            (1.5, 0.5),
            (4.5, 4.5),
            (4.5, -1.0),
            (1.5, -4.5),
            (-4.5, -4.5),
        ]
        self.wp_idx = 0

        self.x = -4.5
        self.y = -4.5
        self.yaw = 0.0
        self.front_dist = 8.0
        self.left_dist = 8.0
        self.right_dist = 8.0

        self.path = Path()
        self.path.header.frame_id = 'map'

        self.odom_sub = self.create_subscription(Odometry, '/odom', self.odom_callback, 10)
        self.scan_sub = self.create_subscription(LaserScan, '/scan', self.scan_callback, 10)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.path_pub = self.create_publisher(Path, '/drone_path', 10)

        self.timer = self.create_timer(0.1, self.control_loop)
        self.get_logger().info('Mission Manager active — executing autonomous search.')

    def odom_callback(self, msg: Odometry):
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        self.yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))

        pose = PoseStamped()
        pose.header = msg.header
        pose.header.frame_id = 'map'
        pose.pose.position = msg.pose.pose.position
        self.path.poses.append(pose)
        if len(self.path.poses) > 1500:
            self.path.poses.pop(0)
        self.path_pub.publish(self.path)

    def scan_callback(self, msg: LaserScan):
        n = len(msg.ranges)
        if n == 0:
            return
        mid = n // 2
        sector = max(1, n // 12)
        self.front_dist = min(msg.ranges[mid - sector : mid + sector])
        self.right_dist = min(msg.ranges[mid - 3 * sector : mid - sector])
        self.left_dist = min(msg.ranges[mid + sector : mid + 3 * sector])

    def control_loop(self):
        cmd = Twist()

        # Reactive wall avoidance
        if self.front_dist < 0.9:
            cmd.linear.x = 0.0
            cmd.angular.z = 1.2 if self.left_dist > self.right_dist else -1.2
            self.cmd_pub.publish(cmd)
            return

        tx, ty = self.waypoints[self.wp_idx]
        dx = tx - self.x
        dy = ty - self.y
        dist = math.hypot(dx, dy)

        if dist < 0.45:
            self.get_logger().info(f'Reached waypoint {self.wp_idx + 1}/{len(self.waypoints)}')
            self.wp_idx = (self.wp_idx + 1) % len(self.waypoints)
            return

        target_yaw = math.atan2(dy, dx)
        yaw_err = math.atan2(math.sin(target_yaw - self.yaw), math.cos(target_yaw - self.yaw))

        cmd.angular.z = max(-1.5, min(1.5, 2.0 * yaw_err))
        cmd.linear.x = 0.85 if abs(yaw_err) < 0.5 else 0.15
        self.cmd_pub.publish(cmd)


def main(args=None):
    rclpy.init(args=args)
    node = MissionManager()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()