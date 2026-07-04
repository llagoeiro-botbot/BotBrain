#!/usr/bin/env python3
"""Simulated TurtleBot4 command bridge.

Forwards velocity commands from twist_mux to the simulator's diff-drive
controller. TurtleBot4 is a differential-drive robot, so there are no quadruped
modes (stand / sit / lie down / etc.) - just velocity plus an emergency stop.

    cmd_vel_out (geometry_msgs/Twist, from twist_mux)
        -> /diffdrive_controller/cmd (geometry_msgs/TwistStamped)

The diff-drive controller expects a *stamped* Twist, so the incoming Twist is
wrapped in a TwistStamped with the current time. In simulation the node must run
with use_sim_time:=true so the stamp is on the /clock timeline (otherwise the
controller sees the command as stale and ignores it).
"""
import rclpy
from rclpy.lifecycle import LifecycleNode, TransitionCallbackReturn
from rclpy.executors import SingleThreadedExecutor

from geometry_msgs.msg import Twist, TwistStamped
from std_srvs.srv import SetBool
from bot_custom_interfaces.msg import RobotStatus


class Tb4SimWrite(LifecycleNode):

    def __init__(self):
        super().__init__('robot_write_node')

        self.declare_parameter('prefix', '')
        self.declare_parameter('cmd_vel_topic', '/diffdrive_controller/cmd_vel')
        # Frame the velocity is expressed in (base frame); prefixed with the
        # robot namespace. Most controllers ignore it, but keep it consistent.
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('status_rate', 2.0)

        self.cmd_frame_id = 'base_link'
        self.emergency_flag = False  # True == motion blocked

        self.cmd_vel_sub = None
        self.cmd_vel_pub = None
        self.status_pub = None
        self.status_timer = None
        self.emergency_srv = None

        self.get_logger().info("Lifecycle node created, in 'unconfigured' state.")

    # ------------------------------------------------------------------ #
    # Lifecycle transitions
    # ------------------------------------------------------------------ #
    def on_configure(self, state) -> TransitionCallbackReturn:
        self.get_logger().info("on_configure() is called.")

        prefix = self.get_parameter('prefix').value or ''
        cmd_vel_topic = self.get_parameter('cmd_vel_topic').value
        self.cmd_frame_id = f"{prefix}{self.get_parameter('base_frame').value}"
        status_rate = float(self.get_parameter('status_rate').value)

        # Output to the simulator's diff-drive controller (stamped Twist).
        self.cmd_vel_pub = self.create_publisher(TwistStamped, cmd_vel_topic, 10)

        # Status back to the BotBrain stack (namespaced).
        self.status_pub = self.create_publisher(RobotStatus, 'robot_status', 1)
        self.status_timer = self.create_timer(
            1.0 / status_rate if status_rate > 0 else 0.5, self._status_cb)
        self.status_timer.cancel()

        # Velocity commands from twist_mux (namespaced relative topic).
        self.cmd_vel_sub = self.create_subscription(
            Twist, 'cmd_vel_out', self._cmd_vel_cb, 10)

        self.emergency_srv = self.create_service(
            SetBool, 'emergency_stop', self._handle_emergency)

        self.get_logger().info(
            f"Configured. cmd_vel_out -> '{cmd_vel_topic}' (TwistStamped, "
            f"frame '{self.cmd_frame_id}').")
        return TransitionCallbackReturn.SUCCESS

    def on_activate(self, state) -> TransitionCallbackReturn:
        self.get_logger().info("on_activate() is called.")
        super().on_activate(state)
        self.status_timer.reset()
        self.cmd_vel_pub.publish(self._stamped(Twist()))  # ensure stopped
        return TransitionCallbackReturn.SUCCESS

    def on_deactivate(self, state) -> TransitionCallbackReturn:
        self.get_logger().info("on_deactivate() is called.")
        self.status_timer.cancel()
        self.cmd_vel_pub.publish(self._stamped(Twist()))  # stop on deactivate
        super().on_deactivate(state)
        return TransitionCallbackReturn.SUCCESS

    def on_cleanup(self, state) -> TransitionCallbackReturn:
        self.get_logger().info("on_cleanup() is called.")
        self.destroy_timer(self.status_timer)
        self.destroy_subscription(self.cmd_vel_sub)
        self.destroy_publisher(self.cmd_vel_pub)
        self.destroy_publisher(self.status_pub)
        self.destroy_service(self.emergency_srv)
        self.get_logger().info("Node cleaned up successfully.")
        return TransitionCallbackReturn.SUCCESS

    def on_shutdown(self, state) -> TransitionCallbackReturn:
        self.get_logger().info("on_shutdown() is called.")
        self.on_cleanup(state)
        return TransitionCallbackReturn.SUCCESS

    # ------------------------------------------------------------------ #
    # Helpers / callbacks
    # ------------------------------------------------------------------ #
    def _stamped(self, twist: Twist) -> TwistStamped:
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.cmd_frame_id
        msg.twist = twist
        return msg

    def _cmd_vel_cb(self, msg: Twist):
        if self.emergency_flag:
            self.cmd_vel_pub.publish(self._stamped(Twist()))
            return
        self.cmd_vel_pub.publish(self._stamped(msg))

    def _handle_emergency(self, request, response):
        # Toggle: block motion (publish zero) or resume.
        if not self.emergency_flag:
            self.emergency_flag = True
            self.cmd_vel_pub.publish(self._stamped(Twist()))
            response.message = "Emergency Stop Set"
        else:
            self.emergency_flag = False
            response.message = "Emergency Stop Reset"
        response.success = True
        return response

    def _status_cb(self):
        status = RobotStatus()
        status.emergency_stop = self.emergency_flag
        status.light_state = False
        status.obstacle_avoidance_state = False
        self.status_pub.publish(status)


def main(args=None):
    rclpy.init(args=args)
    node = Tb4SimWrite()
    executor = SingleThreadedExecutor()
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
