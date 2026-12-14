import math
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from visualization_msgs.msg import Marker, MarkerArray


class SurvivorDetector(Node):
    def __init__(self):
        super().__init__('survivor_detector')

        self.declare_parameter('use_yolo', False)
        self.declare_parameter('model_path', 'best.pt')
        self.use_yolo = self.get_parameter('use_yolo').value
        self.model_path = self.get_parameter('model_path').value

        self.model = None
        if self.use_yolo:
            try:
                from ultralytics import YOLO
                self.model = YOLO(self.model_path)
                self.get_logger().info(f'Loaded YOLOv8 weights from {self.model_path}')
            except Exception as e:
                self.get_logger().warn(f'YOLO load failed ({e}); falling back to sim detector.')

        # Ground-truth survivor locations for simulated sensor cone detection
        self.sim_targets = [
            (3.5, 3.5),
            (-3.2, 2.8),
            (2.8, -3.5),
            (-3.8, -2.5),
        ]
        self.tagged = []

        self.odom_sub = self.create_subscription(Odometry, '/odom', self.odom_callback, 10)
        self.tag_pub = self.create_publisher(MarkerArray, '/detected_survivors', 10)
        self.timer = self.create_timer(0.5, self.publish_tags)
        self.get_logger().info('Survivor Detector initialized.')

    def odom_callback(self, msg: Odometry):
        dx_pos = msg.pose.pose.position.x
        dy_pos = msg.pose.pose.position.y

        for sx, sy in self.sim_targets:
            if math.hypot(sx - dx_pos, sy - dy_pos) < 1.8:
                if not any(math.hypot(sx - tx, sy - ty) < 0.5 for tx, ty in self.tagged):
                    self.tagged.append((sx, sy))
                    self.get_logger().info(
                        f'SURVIVOR DETECTED #{len(self.tagged)} at ({sx:.2f}, {sy:.2f})'
                    )

    def publish_tags(self):
        now = self.get_clock().now().to_msg()
        markers = MarkerArray()

        for idx, (sx, sy) in enumerate(self.tagged):
            pin = Marker()
            pin.header.frame_id = 'map'
            pin.header.stamp = now
            pin.ns = 'tagged_survivors'
            pin.id = idx
            pin.type = Marker.SPHERE
            pin.action = Marker.ADD
            pin.pose.position.x = sx
            pin.pose.position.y = sy
            pin.pose.position.z = 1.1
            pin.scale.x = 0.45
            pin.scale.y = 0.45
            pin.scale.z = 0.45
            pin.color.r = 0.1
            pin.color.g = 0.95
            pin.color.b = 0.2
            pin.color.a = 1.0
            markers.markers.append(pin)

        self.tag_pub.publish(markers)


def main(args=None):
    rclpy.init(args=args)
    node = SurvivorDetector()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()