"""FxT-ASMC trajectory-tracking node for the TurtleBot3 Burger (option b').

/odom  ──►  reference ─► kinematic controller (Eq. 36) ─► v_c ─► FxT-ASMC (Eq. 11-16) ─► /cmd_vel

The robot's pose at start-up is taken as its starting pose q0 = (start_x, start_y, start_yaw)
relative to the reference start, so runs can be repeated without restarting Gazebo.
After `duration` seconds the robot stops, and the log and figures are written to
results/<run_name>/.

inner_loop:=false sends v_c straight to /cmd_vel (kinematic controller only), as a
baseline for showing what the FxT-ASMC inner loop adds. inner_controller:=casmc swaps
the inner loop for the paper's classical C-ASMC (Eq. 33-35), the baseline of S5. The node publishes its tracking
time on /fxt/tracking_time so that the disturbance node can switch disturbances on at
fixed times. It listens to /fxt/disturbance for logging only; the controller never
uses it.

    ros2 launch fxt_asmc_controller track.launch.py
"""
import csv
import math
import os
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, Twist, TwistStamped
from nav_msgs.msg import Odometry, Path
from std_msgs.msg import Float64
from geometry_msgs.msg import Vector3
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions

from fxt_asmc_controller.core import (CASMC, CASMCParams, FxTASMC, FxTASMCParams, KinematicGains,
                                      kinematic_control, limit_cmd, posture_error)
from fxt_asmc_controller.trajectories import compose, inverse, make_trajectory

RESULTS = os.path.join(os.path.dirname(os.path.dirname(os.path.realpath(__file__))), 'results')

LOG_FIELDS = ['t', 'x', 'y', 'phi', 'xd', 'yd', 'phid', 'ex', 'ey', 'ephi', 'vc', 'wc', 'v', 'w',
              'u_v', 'u_w', 'ev', 'ew', 'sigma_v', 'sigma_w', 'gamma_v', 'gamma_w', 'd_v', 'd_w']


def yaw_from_quat(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class FxTController(Node):
    def __init__(self):
        super().__init__('fxt_controller')
        P = {  # name: default
            'trajectory': 'circle', 'size': 1.0, 'v_ref': 0.15,
            'start_x': -0.3, 'start_y': 0.1, 'start_yaw': 0.0,
            'duration': 40.0, 'start_delay': 1.0, 'run_name': '',
            'kx': 1.0, 'ky': 50.0, 'kphi': 10.0,
            'lam1': 5.0, 'lam2': 5.0, 'beta': 1.5, 'delta': 0.3, 'a': 1.7, 'b': 0.7,
            'Ka': 1.0, 'Kb': 0.5, 'eps': 0.05, 'xi': 2.1, 'eta': 1.1,
            'k_adapt0': 100.0, 'k_adapt1': 100.0,
            'tau_v': 0.13, 'tau_w': 0.05, 'v_max': 0.22, 'w_max': 2.84,
            'wheel_max': 0.22, 'wheel_separation': 0.160,
            'cmd_stamped': True, 'inner_loop': True, 'inner_controller': 'fxt',
            'casmc_lam': 10.0, 'casmc_beta': 0.5, 'casmc_alpha1': 0.01, 'casmc_alpha2': 1.0,
            'max_range': 0.0, 'odom_timeout': 0.5,   # real-robot safety (max_range 0 = off)
        }
        for name, default in P.items():
            self.declare_parameter(name, default)
        g = lambda n: self.get_parameter(n).value  # noqa: E731

        self.traj = make_trajectory(g('trajectory'), g('size'), g('v_ref'))
        self.q0 = np.array([g('start_x'), g('start_y'), g('start_yaw')])
        self.duration, self.delay = g('duration'), g('start_delay')
        self.kin = KinematicGains(g('kx'), g('ky'), g('kphi'))
        two = lambda n: (g(n), g(n))  # noqa: E731
        self.inner_name = g('inner_controller').lower()
        if self.inner_name == 'casmc':
            self.ctl = CASMC(CASMCParams(lam=two('casmc_lam'), beta=two('casmc_beta'),
                                         alpha1=g('casmc_alpha1'), alpha2=g('casmc_alpha2')))
        elif self.inner_name == 'fxt':
            self.ctl = FxTASMC(FxTASMCParams(
                lam1=two('lam1'), lam2=two('lam2'), beta=g('beta'), delta=g('delta'), a=g('a'), b=g('b'),
                Ka=two('Ka'), Kb=two('Kb'), eps=two('eps'), xi=two('xi'), eta=two('eta'),
                k_adapt0=g('k_adapt0'), k_adapt1=g('k_adapt1')))
        else:
            raise ValueError(f"inner_controller must be 'fxt' or 'casmc', not {self.inner_name!r}")
        self.tau = np.array([g('tau_v'), g('tau_w')])
        self.vmax, self.wmax = g('v_max'), g('w_max')
        self.wheel_max, self.half_track = g('wheel_max'), g('wheel_separation') / 2.0
        self.stamped = g('cmd_stamped')
        self.inner_loop = g('inner_loop')
        self.max_range, self.odom_timeout = g('max_range'), g('odom_timeout')

        run = g('run_name') or time.strftime('run_%Y%m%d_%H%M%S')
        self.out_dir = os.path.join(RESULTS, run)

        self.cmd_pub = self.create_publisher(TwistStamped if self.stamped else Twist, 'cmd_vel', 10)
        # direct line to the robot for stop commands; the launch file remaps it to /cmd_vel, so the
        # robot is stopped even when /cmd_vel is routed through the disturbance node
        self.stop_pub = self.create_publisher(TwistStamped if self.stamped else Twist, 'cmd_vel_stop', 10)
        self.ref_pub = self.create_publisher(Path, 'fxt/reference_path', 1)
        self.act_pub = self.create_publisher(Path, 'fxt/actual_path', 1)
        self.time_pub = self.create_publisher(Float64, 'fxt/tracking_time', 10)
        self.create_subscription(Odometry, 'odom', self.on_odom, 20)
        self.create_subscription(Vector3, 'fxt/disturbance', self.on_disturbance, 10)
        self.dist = (0.0, 0.0)

        self.T = None            # transform reference frame F -> odom
        self.t0 = None
        self.last_stamp = None
        self.vc_prev = None
        self.rows = []
        self.actual = Path()
        self.actual.header.frame_id = 'odom'
        self.done = False
        self.created = time.monotonic()
        self.last_odom_wall = None
        self.stalled = False
        self.create_timer(5.0, self.check_odom)
        self.create_timer(0.1, self.watchdog)
        if not self.inner_loop:
            self.get_logger().warn('inner_loop=false: kinematic controller only (baseline run)')
        elif self.inner_name == 'casmc':
            self.get_logger().warn('inner_controller=casmc: classical C-ASMC inner loop (baseline run)')
        self.get_logger().info(f"waiting for /odom ... ({g('trajectory')}, v_ref={g('v_ref')} m/s, "
                               f"start offset {tuple(self.q0)}, {self.duration:.0f} s)")

    # ------------------------------------------------------------------
    def on_odom(self, msg):
        if self.done:
            return
        stamp = msg.header.stamp.sec + 1e-9 * msg.header.stamp.nanosec
        p = msg.pose.pose
        q = np.array([p.position.x, p.position.y, yaw_from_quat(p.orientation)])
        v_meas = np.array([msg.twist.twist.linear.x, msg.twist.twist.angular.z])
        self.last_odom_wall = time.monotonic()
        if self.stalled:
            self.stalled = False
            self.get_logger().info('/odom is back, tracking continues')

        if self.T is None:                      # first message: fix the reference frame
            self.q_start = q.copy()
            self.T = compose(q, inverse(self.q0))
            self.t0 = stamp + self.delay
            self.publish_reference()
            self.get_logger().info('tracking starts in %.1f s' % self.delay)
            return

        t = stamp - self.t0
        if t < 0.0:
            self.send(0.0, 0.0)
            return
        if t > self.duration:
            self.finish()
            return
        if self.max_range > 0 and math.hypot(*(q[:2] - self.q_start[:2])) > self.max_range:
            self.get_logger().error(f'robot is more than max_range = {self.max_range} m from its start: '
                                    'STOPPING (safety)')
            self.finish()
            return

        dt = 1.0 / 30.0 if self.last_stamp is None else min(max(stamp - self.last_stamp, 1e-3), 0.2)
        self.last_stamp = stamp

        q_d_F, v_d, w_d = self.traj(t)
        q_d = compose(self.T, q_d_F)            # reference in odom
        e_p = posture_error(q, q_d)
        v_c, _ = self.limit(kinematic_control(e_p, v_d, w_d, self.kin))
        v_c_dot = np.zeros(2) if self.vc_prev is None else (v_c - self.vc_prev) / dt
        self.vc_prev = v_c

        self.time_pub.publish(Float64(data=float(t)))
        if self.inner_loop:
            f0 = -v_meas / self.tau
            g0 = np.diag(1.0 / self.tau)
            u, limited = self.limit(self.ctl.step(v_c, v_c_dot, v_meas, f0, g0, dt))
            if limited:
                self.ctl.hold()             # anti-windup: no integration while the command is limited
            L = self.ctl.last
            e, sigma, gamma = L['e'], L['sigma'], L['Gamma']
        else:                                   # baseline: kinematic controller only
            u = v_c
            e, sigma, gamma = v_c - v_meas, np.zeros(2), np.zeros(2)
        self.send(u[0], u[1])

        qF = compose(inverse(self.T), q)        # robot in the reference frame (for plots)
        self.rows.append([t, *qF, *q_d_F, *e_p, *v_c, *v_meas, *u, *e, *sigma, *gamma, *self.dist])

        ps = PoseStamped()
        ps.header = msg.header
        ps.pose = msg.pose.pose
        self.actual.poses.append(ps)
        if len(self.rows) % 6 == 0:
            self.actual.header.stamp = msg.header.stamp
            self.act_pub.publish(self.actual)
        if len(self.rows) % 30 == 0:
            self.publish_reference()
            self.get_logger().info(f't={t:5.1f}s  |e_pos|={math.hypot(e_p[0], e_p[1]):.3f} m  '
                                   f'e_phi={e_p[2]:+.3f} rad')

    def on_disturbance(self, msg):
        self.dist = (msg.x, msg.z)

    def watchdog(self):
        """Stop the robot if odometry stops arriving during a run (Wi-Fi drop on the real robot)."""
        if self.done or self.last_odom_wall is None or self.stalled:
            return
        if time.monotonic() - self.last_odom_wall > self.odom_timeout:
            self.stalled = True
            self.send_stop()
            self.get_logger().error(f'no /odom for {self.odom_timeout} s: robot stopped (watchdog)')

    def check_odom(self):
        if self.T is None:
            self.get_logger().warn(
                f'no /odom message for {time.monotonic() - self.created:.0f} s. Is Gazebo running and '
                'not paused (the ⏸/▶ button, bottom-left)? If it is frozen, restart sim.launch.py.')

    # ------------------------------------------------------------------
    def limit(self, u):
        return limit_cmd(u, self.vmax, self.wmax, self.wheel_max, self.half_track)

    def send(self, v, w, pub=None):
        if self.stamped:
            msg = TwistStamped()
            msg.header.stamp = self.get_clock().now().to_msg()
            tw = msg.twist
        else:
            msg = tw = Twist()
        tw.linear.x, tw.angular.z = float(v), float(w)
        (pub or self.cmd_pub).publish(msg)

    def send_stop(self):
        for _ in range(3):
            self.send(0.0, 0.0)
            self.send(0.0, 0.0, self.stop_pub)

    def publish_reference(self):
        path = Path()
        path.header.frame_id = 'odom'
        path.header.stamp = self.get_clock().now().to_msg()
        for k in range(int(self.duration * 5) + 1):
            qd = compose(self.T, self.traj(k / 5.0)[0])
            ps = PoseStamped()
            ps.header = path.header
            ps.pose.position.x, ps.pose.position.y = float(qd[0]), float(qd[1])
            ps.pose.orientation.z, ps.pose.orientation.w = math.sin(qd[2] / 2), math.cos(qd[2] / 2)
            path.poses.append(ps)
        self.ref_pub.publish(path)

    def finish(self):
        self.done = True
        self.send_stop()
        os.makedirs(self.out_dir, exist_ok=True)
        with open(os.path.join(self.out_dir, 'log.csv'), 'w', newline='') as f:
            wr = csv.writer(f)
            wr.writerow(LOG_FIELDS)
            wr.writerows(self.rows)
        try:   # imported here so a missing matplotlib can't stop the robot run; log.csv is already saved
            from fxt_asmc_controller.plot_results import plot
            _, summary = plot(self.out_dir)
            for line in summary.strip().splitlines():
                self.get_logger().info(line)
        except Exception as exc:
            self.get_logger().warn(f'plotting failed: {exc}')
        self.get_logger().info(f'run finished, results in {self.out_dir}')
        raise SystemExit


def main():
    # no rclpy signal handler: Ctrl+C then raises KeyboardInterrupt while the node can still
    # publish, so finish() really sends the stop command to the robot
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = FxTController()
    try:
        rclpy.spin(node)
    except SystemExit:
        pass
    except KeyboardInterrupt:          # Ctrl+C: stop the robot, still save what was recorded
        if node.rows and not node.done:
            try:
                node.finish()
            except SystemExit:
                pass
        else:
            node.send_stop()
    node.destroy_node()
    rclpy.try_shutdown()
