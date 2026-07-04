#!/usr/bin/env python3
"""Simulated TurtleBot3 sensor + camera bridge.

Subscribes to the topics published by the TurtleBot3 simulator (standard ROS
message types already) and republishes them on the standardized, namespaced
BotBrain interface topics.

Sensors:

    sim /odom            -> odom            (nav_msgs/Odometry)
    sim /joint_states    -> joint_states    (sensor_msgs/JointState)

This TurtleBot3 simulator publishes no /scan (no native lidar); `scan` is
produced downstream by depthimage_to_laserscan from the depth cameras. The
optional /scan bridge below is auto-skipped when there is no namespace (source
already equals destination) and simply stays idle when namespaced.

The simulator has no battery, so this node also publishes a fixed 100% battery
level on `battery` (sensor_msgs/BatteryState) so the dashboard shows a healthy
robot. The level/voltage/rate are parameters (battery_percentage in 0..1).

Cameras (per camera in the `cameras` param), renamed to the RealSense-style
names the perception pipeline expects (RTAB-Map + depthimage_to_laserscan):

    sim /<cam>_camera/image        -> <cam>_camera/color/image_raw
    sim /<cam>_camera/camera_info  -> <cam>_camera/color/camera_info
                                      <cam>_camera/depth/camera_info
    sim /<cam>_camera/depth_image  -> <cam>_camera/aligned_depth_to_color/image_raw
                                      <cam>_camera/depth/image_rect_raw

Frame ids (and joint names) are prefixed with the robot namespace so the data
lines up with the TF tree published for a namespaced robot. When the robot runs
without a namespace (prefix == '') the simulator already publishes on the
correct global topic/frame, so the same-named sensor bridges are skipped to
avoid a self-subscription feedback loop (camera topics are always renamed, so
they are bridged regardless).

The simulator publishes its own odom->base_link transform on /tf. We only
broadcast that transform ourselves when a prefix is set, because the sim's TF
uses unprefixed frame ids that would not match a namespaced stack.
"""
import rclpy
from rclpy.lifecycle import LifecycleNode, TransitionCallbackReturn
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan, JointState, Image, CameraInfo, BatteryState
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster


class Tb3SimRead(LifecycleNode):

    def __init__(self):
        super().__init__('robot_read_node')

        # Output namespace prefix, e.g. 'robot1/' (trailing slash) or ''.
        self.declare_parameter('prefix', '')
        # Source (simulator) topic names. Defaults match `ros2 topic list` from
        # the simulator. Override if the simulator runs under its own namespace.
        self.declare_parameter('odom_topic', '/odom')
        self.declare_parameter('scan_topic', '/scan')
        self.declare_parameter('joint_states_topic', '/joint_states')
        # Cameras to bridge (sim publishes /<cam>_camera/{image,depth_image,camera_info}).
        self.declare_parameter('cameras', ['front', 'back'])
        # The simulator has no battery; publish a fixed level so the dashboard
        # shows a healthy robot. percentage is 0..1 (frontend renders *100).
        self.declare_parameter('battery_percentage', 1.0)
        self.declare_parameter('battery_voltage', 16.0)
        self.declare_parameter('battery_rate', 1.0)

        self.prefix = ''

        self.odom_sub = None
        self.scan_sub = None
        self.joint_sub = None
        self.tf_broadcaster = None

        self.odom_pub = None
        self.scan_pub = None
        self.joint_pub = None
        self.battery_pub = None
        self.battery_timer = None

        # Camera communicators (filled per camera in on_configure).
        self.camera_subs = []
        self.camera_pubs = []

        self.publish_tf = False

        self.get_logger().info("Lifecycle node created, in 'unconfigured' state.")

    # ------------------------------------------------------------------ #
    # Lifecycle transitions
    # ------------------------------------------------------------------ #
    def on_configure(self, state) -> TransitionCallbackReturn:
        self.get_logger().info("on_configure() is called.")

        self.prefix = self.get_parameter('prefix').value or ''
        self.get_logger().info(f"Using prefix: '{self.prefix}'")
        # Only broadcast odom->base_link ourselves when namespaced (see module doc).
        self.publish_tf = self.prefix != ''

        odom_topic = self.get_parameter('odom_topic').value
        scan_topic = self.get_parameter('scan_topic').value
        joint_topic = self.get_parameter('joint_states_topic').value
        cameras = list(self.get_parameter('cameras').value or [])

        # Image/scan streams commonly use sensor-data (best-effort) QoS in
        # simulation; odom/joint_states/camera_info use reliable QoS.
        sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=5)
        reliable_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10)

        self.tf_broadcaster = TransformBroadcaster(self)

        # Each sensor bridge is only created when source != destination, so an
        # empty prefix (sim already on the right global topic) never self-loops.
        if self._wants_bridge(odom_topic, 'odom'):
            self.odom_pub = self.create_publisher(Odometry, 'odom', reliable_qos)
            self.odom_sub = self.create_subscription(
                Odometry, odom_topic, self._odom_cb, reliable_qos)

        if self._wants_bridge(scan_topic, 'scan'):
            self.scan_pub = self.create_publisher(LaserScan, 'scan', sensor_qos)
            self.scan_sub = self.create_subscription(
                LaserScan, scan_topic, self._scan_cb, sensor_qos)

        if self._wants_bridge(joint_topic, 'joint_states'):
            self.joint_pub = self.create_publisher(JointState, 'joint_states', reliable_qos)
            self.joint_sub = self.create_subscription(
                JointState, joint_topic, self._joint_cb, reliable_qos)

        for cam in cameras:
            self._setup_camera(cam, sensor_qos, reliable_qos)
        self.get_logger().info(f"Bridging cameras: {cameras}")

        # Fixed battery status (the simulator has no battery). Started cancelled;
        # it only publishes while the node is active.
        battery_rate = float(self.get_parameter('battery_rate').value)
        self.battery_pub = self.create_publisher(BatteryState, 'battery', reliable_qos)
        self.battery_timer = self.create_timer(
            1.0 / battery_rate if battery_rate > 0 else 1.0, self._battery_cb)
        self.battery_timer.cancel()

        self.get_logger().info("Node configured successfully.")
        return TransitionCallbackReturn.SUCCESS

    def on_activate(self, state) -> TransitionCallbackReturn:
        self.get_logger().info("on_activate() is called.")
        super().on_activate(state)
        if self.battery_timer is not None:
            self.battery_timer.reset()
        return TransitionCallbackReturn.SUCCESS

    def on_deactivate(self, state) -> TransitionCallbackReturn:
        self.get_logger().info("on_deactivate() is called.")
        if self.battery_timer is not None:
            self.battery_timer.cancel()
        super().on_deactivate(state)
        return TransitionCallbackReturn.SUCCESS

    def on_cleanup(self, state) -> TransitionCallbackReturn:
        self.get_logger().info("on_cleanup() is called.")
        if self.battery_timer is not None:
            self.destroy_timer(self.battery_timer)
            self.battery_timer = None
        for sub in (self.odom_sub, self.scan_sub, self.joint_sub, *self.camera_subs):
            if sub is not None:
                self.destroy_subscription(sub)
        for pub in (self.odom_pub, self.scan_pub, self.joint_pub,
                    self.battery_pub, *self.camera_pubs):
            if pub is not None:
                self.destroy_publisher(pub)
        self.battery_pub = None
        self.camera_subs = []
        self.camera_pubs = []
        self.tf_broadcaster = None
        self.get_logger().info("Node cleaned up successfully.")
        return TransitionCallbackReturn.SUCCESS

    def on_shutdown(self, state) -> TransitionCallbackReturn:
        self.get_logger().info("on_shutdown() is called.")
        self.on_cleanup(state)
        return TransitionCallbackReturn.SUCCESS

    # ------------------------------------------------------------------ #
    # Camera setup
    # ------------------------------------------------------------------ #
    def _setup_camera(self, cam, sub_qos, pub_qos):
        """Wire the sim camera image + depth topics to the RealSense-style interface.

        Subscriptions use best-effort QoS (compatible with whatever QoS the
        simulator publishes); publications use reliable QoS so downstream
        consumers connect regardless of their own QoS - in particular
        realsense_compressed_node subscribes reliable.
        """
        color_img = self.create_publisher(Image, f'{cam}_camera/color/image_raw', pub_qos)
        aligned_depth = self.create_publisher(Image, f'{cam}_camera/aligned_depth_to_color/image_raw', pub_qos)
        depth_rect = self.create_publisher(Image, f'{cam}_camera/depth/image_rect_raw', pub_qos)
        color_info = self.create_publisher(CameraInfo, f'{cam}_camera/color/camera_info', pub_qos)
        depth_info = self.create_publisher(CameraInfo, f'{cam}_camera/depth/camera_info', pub_qos)
        self.camera_pubs += [color_img, aligned_depth, depth_rect, color_info, depth_info]

        self.camera_subs.append(self.create_subscription(
            Image, f'/{cam}_camera/image',
            lambda m, p=color_img: self._relay_framed(m, p), sub_qos))
        self.camera_subs.append(self.create_subscription(
            Image, f'/{cam}_camera/depth_image',
            lambda m, a=aligned_depth, d=depth_rect: self._relay_depth(m, a, d), sub_qos))
        self.camera_subs.append(self.create_subscription(
            CameraInfo, f'/{cam}_camera/camera_info',
            lambda m, c=color_info, d=depth_info: self._relay_info(m, c, d), sub_qos))

    # ------------------------------------------------------------------ #
    # Helpers
    # ------------------------------------------------------------------ #
    def _wants_bridge(self, source_topic: str, dest_relative: str) -> bool:
        """True unless the source already resolves to the destination topic."""
        ns = self.get_namespace().rstrip('/')
        dest_resolved = f'{ns}/{dest_relative}' if ns else f'/{dest_relative}'
        if source_topic == dest_resolved:
            self.get_logger().warn(
                f"Skipping bridge for '{source_topic}': source already matches "
                f"destination '{dest_resolved}' (set a robot namespace to enable it).")
            return False
        return True

    def _framed(self, frame_id: str) -> str:
        """Prepend the namespace prefix to a frame id (no-op when prefix is empty)."""
        return f'{self.prefix}{frame_id}'

    # ------------------------------------------------------------------ #
    # Sensor callbacks
    # ------------------------------------------------------------------ #
    def _odom_cb(self, msg: Odometry):
        msg.header.frame_id = self._framed(msg.header.frame_id or 'odom')
        msg.child_frame_id = self._framed(msg.child_frame_id or 'base_link')
        self.odom_pub.publish(msg)

        if self.publish_tf:
            tf = TransformStamped()
            tf.header.stamp = msg.header.stamp
            tf.header.frame_id = msg.header.frame_id
            tf.child_frame_id = msg.child_frame_id
            tf.transform.translation.x = msg.pose.pose.position.x
            tf.transform.translation.y = msg.pose.pose.position.y
            tf.transform.translation.z = msg.pose.pose.position.z
            tf.transform.rotation = msg.pose.pose.orientation
            self.tf_broadcaster.sendTransform(tf)

    def _scan_cb(self, msg: LaserScan):
        msg.header.frame_id = self._framed(msg.header.frame_id or 'base_scan')
        self.scan_pub.publish(msg)

    def _joint_cb(self, msg: JointState):
        if self.prefix:
            msg.name = [f'{self.prefix}{n}' for n in msg.name]
        self.joint_pub.publish(msg)

    def _battery_cb(self):
        msg = BatteryState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self._framed('base_link')
        msg.percentage = float(self.get_parameter('battery_percentage').value)
        msg.voltage = float(self.get_parameter('battery_voltage').value)
        msg.current = 0.0
        msg.present = True
        msg.power_supply_status = BatteryState.POWER_SUPPLY_STATUS_FULL
        msg.power_supply_health = BatteryState.POWER_SUPPLY_HEALTH_GOOD
        msg.power_supply_technology = BatteryState.POWER_SUPPLY_TECHNOLOGY_LION
        self.battery_pub.publish(msg)

    # ------------------------------------------------------------------ #
    # Camera callbacks
    # ------------------------------------------------------------------ #
    def _relay_framed(self, msg, pub):
        if self.prefix:
            msg.header.frame_id = f'{self.prefix}{msg.header.frame_id}'
        pub.publish(msg)

    def _relay_depth(self, msg, aligned_pub, rect_pub):
        if self.prefix:
            msg.header.frame_id = f'{self.prefix}{msg.header.frame_id}'
        aligned_pub.publish(msg)
        rect_pub.publish(msg)

    def _relay_info(self, msg, color_pub, depth_pub):
        if self.prefix:
            msg.header.frame_id = f'{self.prefix}{msg.header.frame_id}'
        color_pub.publish(msg)
        depth_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = Tb3SimRead()
    executor = rclpy.executors.SingleThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
