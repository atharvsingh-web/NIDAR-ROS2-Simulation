import math
import numpy as np
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, TransformStamped, Point
from nav_msgs.msg import Odometry, OccupancyGrid
from sensor_msgs.msg import LaserScan
from visualization_msgs.msg import Marker, MarkerArray
from tf2_ros import TransformBroadcaster


class ArenaSimulator(Node):
    def __init__(self):
        super().__init__('arena_simulator')

        # Arena dimensions: 12m x 12m at 0.1m resolution
        self.res = 0.1
        self.width = 120
        self.height = 120
        self.origin_x = -6.0
        self.origin_y = -6.0

        self.grid = np.zeros((self.height, self.width), dtype=np.int8)
        self._build_arena()

        # Dummy survivor world coordinates (x, y)
        self.survivors = [
            (3.5, 3.5),
            (-3.2, 2.8),
            (2.8, -3.5),
            (-3.8, -2.5),
        ]

        # Drone state
        self.x = -4.5
        self.y = -4.5
        self.yaw = 0.0
        self.vx = 0.0
        self.vy = 0.0
        self.wz = 0.0

        self.cmd_sub = self.create_subscription(Twist, '/cmd_vel', self.cmd_callback, 10)
        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
        self.scan_pub = self.create_publisher(LaserScan, '/scan', 10)
        self.map_pub = self.create_publisher(OccupancyGrid, '/map', 10)
        self.marker_pub = self.create_publisher(MarkerArray, '/arena_markers', 10)
        self.tf_broadcaster = TransformBroadcaster(self)

        self.dt = 0.05  # 20 Hz
        self.timer = self.create_timer(self.dt, self.update)
        self.map_timer = self.create_timer(1.0, self.publish_map_and_markers)
        self.get_logger().info('Arena Simulator started.')

    def _build_arena(self):
        # Outer boundary walls
        self.grid[0, :] = 100
        self.grid[-1, :] = 100
        self.grid[:, 0] = 100
        self.grid[:, -1] = 100

        # Interior maze walls (grid indices)
        self.grid[20:70, 35:38] = 100
        self.grid[50:100, 75:78] = 100
        self.grid[35:38, 55:95] = 100
        self.grid[80:83, 20:55] = 100

    def world_to_grid(self, wx, wy):
        gx = int((wx - self.origin_x) / self.res)
        gy = int((wy - self.origin_y) / self.res)
        return gx, gy

    def is_occupied(self, wx, wy):
        gx, gy = self.world_to_grid(wx, wy)
        if gx < 0 or gx >= self.width or gy < 0 or gy >= self.height:
            return True
        return self.grid[gy, gx] > 50

    def cmd_callback(self, msg: Twist):
        self.vx = msg.linear.x
        self.vy = msg.linear.y
        self.wz = msg.angular.z

    def update(self):
        now = self.get_clock().now().to_msg()

        # Integrate pose
        self.yaw += self.wz * self.dt
        dx = (self.vx * math.cos(self.yaw) - self.vy * math.sin(self.yaw)) * self.dt
        dy = (self.vx * math.sin(self.yaw) + self.vy * math.cos(self.yaw)) * self.dt

        next_x = self.x + dx
        next_y = self.y + dy
        if not self.is_occupied(next_x, next_y):
            self.x = next_x
            self.y = next_y

        qz = math.sin(self.yaw / 2.0)
        qw = math.cos(self.yaw / 2.0)

        # Broadcast map -> odom and odom -> base_link
        t_map = TransformStamped()
        t_map.header.stamp = now
        t_map.header.frame_id = 'map'
        t_map.child_frame_id = 'odom'
        t_map.transform.rotation.w = 1.0
        self.tf_broadcaster.sendTransform(t_map)

        t_odom = TransformStamped()
        t_odom.header.stamp = now
        t_odom.header.frame_id = 'odom'
        t_odom.child_frame_id = 'base_link'
        t_odom.transform.translation.x = self.x
        t_odom.transform.translation.y = self.y
        t_odom.transform.translation.z = 0.5
        t_odom.transform.rotation.z = qz
        t_odom.transform.rotation.w = qw
        self.tf_broadcaster.sendTransform(t_odom)

        # Publish Odometry
        odom = Odometry()
        odom.header.stamp = now
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.position.z = 0.5
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw
        self.odom_pub.publish(odom)

        # Raycast 2D LiDAR
        scan = LaserScan()
        scan.header.stamp = now
        scan.header.frame_id = 'laser_link'
        num_rays = 180
        scan.angle_min = -math.pi
        scan.angle_max = math.pi
        scan.angle_increment = (2.0 * math.pi) / num_rays
        scan.range_min = 0.15
        scan.range_max = 8.0

        ranges = []
        for i in range(num_rays):
            angle = self.yaw + scan.angle_min + i * scan.angle_increment
            dist = scan.range_max
            r = 0.15
            while r < scan.range_max:
                rx = self.x + r * math.cos(angle)
                ry = self.y + r * math.sin(angle)
                if self.is_occupied(rx, ry):
                    dist = r
                    break
                r += 0.05
            ranges.append(float(dist))

        scan.ranges = ranges
        self.scan_pub.publish(scan)

    def publish_map_and_markers(self):
        now = self.get_clock().now().to_msg()

        occ = OccupancyGrid()
        occ.header.stamp = now
        occ.header.frame_id = 'map'
        occ.info.resolution = self.res
        occ.info.width = self.width
        occ.info.height = self.height
        occ.info.origin.position.x = self.origin_x
        occ.info.origin.position.y = self.origin_y
        occ.data = self.grid.flatten().tolist()
        self.map_pub.publish(occ)

        markers = MarkerArray()
        for idx, (sx, sy) in enumerate(self.survivors):
            m = Marker()
            m.header.frame_id = 'map'
            m.header.stamp = now
            m.ns = 'dummy_survivors'
            m.id = idx
            m.type = Marker.CYLINDER
            m.action = Marker.ADD
            m.pose.position.x = sx
            m.pose.position.y = sy
            m.pose.position.z = 0.4
            m.scale.x = 0.35
            m.scale.y = 0.35
            m.scale.z = 0.8
            m.color.r = 1.0
            m.color.g = 0.55
            m.color.b = 0.0
            m.color.a = 0.85
            markers.markers.append(m)

        self.marker_pub.publish(markers)


def main(args=None):
    rclpy.init(args=args)
    node = ArenaSimulator()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()