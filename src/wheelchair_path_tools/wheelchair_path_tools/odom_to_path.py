import rclpy
from rclpy.node import Node

from nav_msgs.msg import Odometry, Path
from geometry_msgs.msg import PoseStamped


class OdomToPath(Node):

    def __init__(self):
        super().__init__('odom_to_path')

        self.path = Path()
        self.path.header.frame_id = 'odom'

        self.last_x = None
        self.last_y = None

        self.sub = self.create_subscription(
            Odometry,
            '/odom',
            self.odom_callback,
            10
        )

        self.pub = self.create_publisher(
            Path,
            '/wheelchair/path',
            10
        )

        self.get_logger().info('Odom to Path started')

    def odom_callback(self, msg):
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y

        add_point = False

        if self.last_x is None:
            add_point = True
        else:
            distance = (
                (x - self.last_x) ** 2 +
                (y - self.last_y) ** 2
            ) ** 0.5

            if distance >= 0.01:
                add_point = True

        if add_point:
            pose = PoseStamped()
            pose.header = msg.header
            pose.pose = msg.pose.pose

            self.path.poses.append(pose)

            self.last_x = x
            self.last_y = y

            self.get_logger().info(
                f'Added point: x={x:.3f}, y={y:.3f}, '
                f'total={len(self.path.poses)}'
            )

        self.path.header.stamp = msg.header.stamp
        self.pub.publish(self.path)


def main(args=None):
    rclpy.init(args=args)

    node = OdomToPath()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
