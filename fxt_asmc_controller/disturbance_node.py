"""Disturbance injector between the controller and the robot.

    controller ──cmd_vel_raw──► [ + d(t), limit ] ──cmd_vel──► robot

With the plant dv/dt = (u - v)/tau, adding d to the command is a disturbance
D = d/tau on the velocity dynamics: an unknown actuator bias plus noise. This is
the /cmd_vel counterpart of the paper's Scenario 2 (Fig. 6), where a step plus
random noise hits channel 1 first and channel 2 later.

    d_v(t) = v_step + v_noise*U(-1,1)   for v_on <= t < v_off
    d_w(t) = w_step + w_noise*U(-1,1)   for w_on <= t < w_off

Each channel acts during a window of finite length, long enough for the controller to bring
the robot back onto the path while the disturbance is still acting. The time t is the
controller's tracking time (/fxt/tracking_time). The window limits are fractions of the
reference lap (/fxt/reference_end): *_on_frac, *_off_frac.
The disturbance actually applied (after limiting to what the Burger's wheels can do) is
published on /fxt/disturbance (Vector3: x = v, z = w) for logging, and the windows on
/fxt/disturbance_windows (latched; [v_on, v_off, w_on, w_off]), which the controller writes
to summary.txt.
"""
import numpy as np
import rclpy
from geometry_msgs.msg import Twist, TwistStamped, Vector3
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import Float64, Float64MultiArray

from fxt_asmc_controller.core import limit_cmd


class DisturbanceInjector(Node):
    def __init__(self):
        super().__init__('fxt_disturbance')
        P = {'v_step': 0.12, 'v_noise': 0.015, 'v_on_frac': 0.30, 'v_off_frac': 0.45,
             'w_step': 1.5, 'w_noise': 0.25, 'w_on_frac': 0.50, 'w_off_frac': 0.75,
             'v_max': 0.22, 'w_max': 2.84, 'wheel_max': 0.22, 'wheel_separation': 0.160,
             'cmd_stamped': True, 'seed': 7}
        for name, default in P.items():
            self.declare_parameter(name, default)
        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.p = {n: g(n) for n in P}
        self.rng = np.random.default_rng(self.p['seed'])
        self.t = None
        self.t_end = None
        msg_type = TwistStamped if self.p['cmd_stamped'] else Twist
        self.pub = self.create_publisher(msg_type, 'cmd_vel', 10)
        self.dist_pub = self.create_publisher(Vector3, 'fxt/disturbance', 10)
        self.create_subscription(msg_type, 'cmd_vel_raw', self.on_cmd, 10)
        self.create_subscription(Float64, 'fxt/tracking_time', self.on_time, 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.win_pub = self.create_publisher(Float64MultiArray, 'fxt/disturbance_windows', latched)
        self.create_subscription(Float64, 'fxt/reference_end', self.on_end, latched)

    def on_time(self, msg):
        self.t = msg.data

    def on_end(self, msg):
        p, T = self.p, msg.data
        self.t_end = T
        self.v_on, self.v_off = p['v_on_frac'] * T, min(p['v_off_frac'], 1.0) * T
        self.w_on, self.w_off = p['w_on_frac'] * T, min(p['w_off_frac'], 1.0) * T
        self.win_pub.publish(Float64MultiArray(data=[float(x) for x in (self.v_on, self.v_off,
                                                                         self.w_on, self.w_off)]))
        self.get_logger().info(
            f"disturbance: v {p['v_step']}±{p['v_noise']} m/s from {self.v_on:.1f} to {self.v_off:.1f} s, "
            f"ω {p['w_step']}±{p['w_noise']} rad/s from {self.w_on:.1f} to {self.w_off:.1f} s "
            f"(reference ends at {T:.1f} s)")

    def disturbance(self):
        p, t = self.p, self.t
        dv = dw = 0.0
        if t is None or self.t_end is None:
            return dv, dw
        if self.v_on <= t < self.v_off:
            dv = p['v_step'] + p['v_noise'] * self.rng.uniform(-1, 1)
        if self.w_on <= t < self.w_off:
            dw = p['w_step'] + p['w_noise'] * self.rng.uniform(-1, 1)
        return dv, dw

    def on_cmd(self, msg):
        tw = msg.twist if isinstance(msg, TwistStamped) else msg
        v0, w0 = tw.linear.x, tw.angular.z
        dv, dw = self.disturbance()
        if v0 == 0.0 and w0 == 0.0:
            dv = dw = 0.0                      # exact zero = waiting/stop command: pass it through
        p = self.p
        (v, w), _ = limit_cmd((v0 + dv, w0 + dw), p['v_max'], p['w_max'], p['wheel_max'],
                              p['wheel_separation'] / 2.0)
        tw.linear.x, tw.angular.z = float(v), float(w)
        self.pub.publish(msg)
        self.dist_pub.publish(Vector3(x=v - v0, y=0.0, z=w - w0))

    def stop(self):
        msg = TwistStamped() if self.p['cmd_stamped'] else Twist()
        for _ in range(3):
            self.pub.publish(msg)


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = DisturbanceInjector()
    try:
        # short spin_once loop instead of spin(): on Humble, spin() does not return on SIGINT,
        # so launch had to kill the node with SIGTERM at the end of every run
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        node.stop()                     # leave the robot with a zero command
    except ExternalShutdownException:
        pass
    except RuntimeError:
        if rclpy.ok():          # a real error while running
            raise
        # otherwise: launch stopped us in the middle of reading a message, which is harmless
    node.destroy_node()
    rclpy.try_shutdown()
