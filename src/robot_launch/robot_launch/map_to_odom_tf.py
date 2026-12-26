"""Publish the LIO backend's map -> odom correction as the sole map TF edge."""
import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.node import Node
from tf2_ros import TransformBroadcaster


class MapToOdomTf(Node):
    def __init__(self):
        super().__init__('map_to_odom_tf_adapter')
        namespace = self.get_namespace().strip('/')
        self.declare_parameter('map_frame', f'{namespace}/map')
        self.declare_parameter('odom_frame', f'{namespace}/odom')
        self.declare_parameter('correction_topic', 'map_to_odom')
        self.declare_parameter('identity_until_correction', False)
        self.map_frame = self.get_parameter('map_frame').value
        self.odom_frame = self.get_parameter('odom_frame').value
        self.identity_until_correction = self.get_parameter('identity_until_correction').value
        self.source_odom_frame = self.declare_parameter('source_odom_frame', self.odom_frame).value
        self.have_correction = False
        self.tf = TransformBroadcaster(self)
        self.create_subscription(TransformStamped, self.get_parameter('correction_topic').value,
                                 self.on_correction, 10)
        self.create_timer(0.1, self.publish_identity)

    def on_correction(self, message):
        if message.header.frame_id != self.map_frame or message.child_frame_id != self.source_odom_frame:
            self.get_logger().warning(
                f'discarding backend correction with unexpected frames '
                f'{message.header.frame_id}->{message.child_frame_id}')
            return
        self.have_correction = True
        # The private mapping odom and its raw internal origin share axes.
        message.child_frame_id = self.odom_frame
        self.tf.sendTransform(message)

    def publish_identity(self):
        if not self.identity_until_correction or self.have_correction:
            return
        transform = TransformStamped()
        transform.header.stamp = self.get_clock().now().to_msg()
        transform.header.frame_id = self.map_frame
        transform.child_frame_id = self.odom_frame
        transform.transform.rotation.w = 1.0
        self.tf.sendTransform(transform)


def main(args=None):
    rclpy.init(args=args)
    node = MapToOdomTf()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
