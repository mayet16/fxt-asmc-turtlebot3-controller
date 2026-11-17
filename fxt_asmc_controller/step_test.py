"""Identify the Burger's inner speed loop, dv/dt = (u - v)/tau.

Sends a step on /cmd_vel for each channel (v, then w), records the odometry
twist, and fits tau as the 63 % rise time. Writes a CSV and a plot to
results/step_test/ (or out_dir).

    ros2 run fxt_asmc_controller step_test --ros-args -p use_sim_time:=true          # Gazebo
    ros2 run fxt_asmc_controller step_test --ros-args -p out_dir:=$PWD/results/R0_step_test  # real robot
    (add -p cmd_stamped:=false if the robot's /cmd_vel is geometry_msgs/Twist)

The robot drives about 0.45 m straight ahead, then turns on the spot (about 3 rad).
"""
import csv
import os

import rclpy
from geometry_msgs.msg import Twist, TwistStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions

RESULTS = os.path.join(os.path.dirname(os.path.dirname(os.path.realpath(__file__))), 'results')

# (time from start [s], v [m/s], w [rad/s]) — piecewise-constant command schedule
SCHEDULE = [(0.0, 0.0, 0.0), (1.0, 0.15, 0.0), (4.0, 0.0, 0.0),
            (7.0, 0.0, 1.0), (10.0, 0.0, 0.0), (13.0, None, None)]


class StepTest(Node):
    def __init__(self):
        super().__init__('step_test')
        self.declare_parameter('out_dir', os.path.join(RESULTS, 'step_test'))
        self.declare_parameter('cmd_stamped', True)
        self.Msg = TwistStamped if self.get_parameter('cmd_stamped').value else Twist
        self.pub = self.create_publisher(self.Msg, 'cmd_vel', 10)
        self.create_subscription(Odometry, 'odom', self.on_odom, 10)
        self.t0 = None
        self.meas = (0.0, 0.0)
        self.rows = []
        self.create_timer(0.02, self.tick)

    def on_odom(self, msg):
        self.meas = (msg.twist.twist.linear.x, msg.twist.twist.angular.z)
        if self.t0 is None:
            self.t0 = self.now()

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def command(self, t):
        cmd = SCHEDULE[0]
        for row in SCHEDULE:
            if t >= row[0]:
                cmd = row
        return cmd[1], cmd[2]

    def tick(self):
        if self.t0 is None:
            return
        t = self.now() - self.t0
        v, w = self.command(t)
        if v is None:
            self.finish()
            return
        msg = self.Msg()
        if isinstance(msg, TwistStamped):
            msg.header.stamp = self.get_clock().now().to_msg()
        tw = msg.twist if isinstance(msg, TwistStamped) else msg
        tw.linear.x, tw.angular.z = v, w
        self.pub.publish(msg)
        self.rows.append((t, v, w, *self.meas))

    def finish(self):
        self.pub.publish(self.Msg())
        out = self.get_parameter('out_dir').value
        os.makedirs(out, exist_ok=True)
        with open(os.path.join(out, 'step_test.csv'), 'w', newline='') as f:
            wr = csv.writer(f)
            wr.writerow(['t', 'v_cmd', 'w_cmd', 'v_meas', 'w_meas'])
            wr.writerows(self.rows)
        for name, ci, mi, t_on, amp in (('v', 1, 3, 1.0, 0.15), ('w', 2, 4, 7.0, 1.0)):
            tau = rise_time_63(self.rows, mi, t_on, amp)
            self.get_logger().info(f'tau_{name} = {tau:.3f} s' if tau else f'tau_{name}: no rise found')
        try:
            plot(self.rows, os.path.join(out, 'step_test.png'))
        except Exception as exc:  # plotting is optional
            self.get_logger().warn(f'plot failed: {exc}')
        self.get_logger().info(f'results written to {out}')
        raise SystemExit


def rise_time_63(rows, idx, t_on, amp):
    for r in rows:
        if r[0] >= t_on and abs(r[idx]) >= 0.632 * amp:
            return r[0] - t_on
    return None


def plot(rows, path):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    t = [r[0] for r in rows]
    fig, axs = plt.subplots(2, 1, figsize=(7, 5), sharex=True)
    for ax, ci, mi, lab in ((axs[0], 1, 3, 'v [m/s]'), (axs[1], 2, 4, 'ω [rad/s]')):
        ax.step(t, [r[ci] for r in rows], where='post', label='command')
        ax.plot(t, [r[mi] for r in rows], label='odom')
        ax.set_ylabel(lab); ax.grid(alpha=.3); ax.legend()
    axs[1].set_xlabel('t [s]'); axs[0].set_title('Burger speed-loop step response')
    fig.tight_layout(); fig.savefig(path, dpi=120)


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = StepTest()
    try:
        rclpy.spin(node)
    except SystemExit:
        pass
    except KeyboardInterrupt:          # Ctrl+C: make sure the robot stops
        for _ in range(3):
            node.pub.publish(node.Msg())
    node.destroy_node()
    rclpy.try_shutdown()
