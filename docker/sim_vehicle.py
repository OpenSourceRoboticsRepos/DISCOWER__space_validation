#!/usr/bin/env python3
"""Minimal headless stand-in for PX4 SITL + Gazebo: a ROS 2 node that integrates the
repository's own vehicle model (FreeFlyer for ATMOS, smarc_modelling BlueROV for the
underwater robot) with an injected constant disturbance, and talks to the unmodified
upstream `mpc_node` through the same px4_msgs topics the real vehicle uses:

  publishes  fmu/out/vehicle_status (OFFBOARD), vehicle_attitude, vehicle_angular_velocity,
             vehicle_local_position (+ /space_validation/start once the MPC is up)
  subscribes fmu/in/vehicle_thrust_setpoint, fmu/in/vehicle_torque_setpoint (normalised as
             in mpc_node.publish_wrench_setpoint -> un-normalised with the same scaling),
             space_validation/reference_pos_vel, <model>/disturbance_estimate,
             <other>/disturbance_estimate

At the end it prints tracking errors, the EKF disturbance estimates vs the injected value
and vs the plan's robustness bound alpha*D, and the STL robustness of the executed path.
Prints lines starting with "[sim]".
"""
import argparse
import os
import sys
import time
import numpy as np

PKG = "/ws/src/space_validation/space_validation"
sys.path.insert(0, PKG)
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import rclpy  # noqa: E402
from rclpy.node import Node  # noqa: E402
from scipy.spatial.transform import Rotation as R  # noqa: E402
from std_msgs.msg import Bool  # noqa: E402
from geometry_msgs.msg import TwistWithCovarianceStamped  # noqa: E402
from px4_msgs.msg import (VehicleStatus, VehicleAttitude, VehicleAngularVelocity,  # noqa: E402
                          VehicleLocalPosition, VehicleThrustSetpoint, VehicleTorqueSetpoint)
from Utilities.ros.qos_profiles import NORMAL_QOS, RELIABLE_QOS  # noqa: E402
from Utilities.Robots import FreeFlyer  # noqa: E402
from Utilities.smarc_modelling.src.smarc_modelling.vehicles.BlueROV import BlueROV  # noqa: E402
from Utilities.get_reference_trajectory import get_reference_trajectory, ReferenceTrajectory  # noqa: E402

ap = argparse.ArgumentParser()
ap.add_argument("--model", default="atmos", choices=["atmos", "bluerov"])
ap.add_argument("--experiment", default="exp_1")
ap.add_argument("--offset", type=float, nargs=3, default=[0.0, 0.0, 0.0])
ap.add_argument("--fd", type=float, nargs=3, default=[0.0, 0.0, 0.0], help="injected force disturbance [N]")
ap.add_argument("--td", type=float, nargs=3, default=[0.0, 0.0, 0.0], help="injected torque disturbance [Nm]")
ap.add_argument("--extra", type=float, default=3.0, help="seconds simulated after the plan ends")
ap.add_argument("--out", default="/tmp/sim_out")
args, _ros_args = ap.parse_known_args()

OFFBOARD = VehicleStatus.NAVIGATION_STATE_OFFBOARD
other = "bluerov" if args.model == "atmos" else "atmos"
if args.model == "atmos":
    F_scaling = 2 * 1.4
    T_scaling = 4 * 0.12 * 1.4
    robot = FreeFlyer()
else:
    F_scaling = np.array([72, 72, 26])
    T_scaling = np.array([20, 14, 22])
    robot = BlueROV()
Q_PX4 = R.from_euler("z", np.pi / 2)  # mpc_node applies Rz(-pi/2) to ATMOS PX4 data; we apply the inverse

plan = np.load(f"{PKG}/Planning/solutions/{args.experiment}/{args.model}_solution_bezier.npz")
traj = ReferenceTrajectory(r=plan["r"], dr=plan["dr"], q=plan["q"], dt=plan["dt"])
T_plan = float(plan["dt"]) * traj.N
alpha = float(plan["alpha"])
offset = np.array(args.offset)


class Sim(Node):
    def __init__(self):
        super().__init__("osrr_sim_vehicle")
        x0 = get_reference_trajectory(0.0, traj, order="xyz")
        self.x = np.zeros(13)
        self.x[0:3] = x0[0:3] + offset
        self.x[3:7] = x0[3:7]
        self.u = np.zeros(6)
        self.fd = np.array(args.fd)
        self.td = np.array(args.td)
        self.got_cmd = False
        self.started = None
        self.t_last = time.time()
        self.log = []          # t, x(13), u(6)
        self.ref = None
        self.est = {args.model: [], other: []}
        self.n_cmd = 0
        self.pub_status = self.create_publisher(VehicleStatus, "fmu/out/vehicle_status", NORMAL_QOS)
        self.pub_att = self.create_publisher(VehicleAttitude, "fmu/out/vehicle_attitude", NORMAL_QOS)
        self.pub_w = self.create_publisher(VehicleAngularVelocity, "fmu/out/vehicle_angular_velocity", NORMAL_QOS)
        self.pub_pos = self.create_publisher(VehicleLocalPosition, "fmu/out/vehicle_local_position", NORMAL_QOS)
        self.pub_start = self.create_publisher(Bool, "/space_validation/start", RELIABLE_QOS)
        self.create_subscription(VehicleThrustSetpoint, "fmu/in/vehicle_thrust_setpoint", self.on_thrust, NORMAL_QOS)
        self.create_subscription(VehicleTorqueSetpoint, "fmu/in/vehicle_torque_setpoint", self.on_torque, NORMAL_QOS)
        self.create_subscription(VehicleLocalPosition, "space_validation/reference_pos_vel", self.on_ref, 10)
        for m in (args.model, other):
            self.create_subscription(TwistWithCovarianceStamped, f"{m}/disturbance_estimate",
                                     lambda msg, m=m: self.on_est(m, msg), 10)
        self.timer = self.create_timer(0.02, self.step)
        self.done = False

    def on_thrust(self, msg):
        self.u[0:3] = np.array(msg.xyz) * F_scaling
        self.n_cmd += 1
        if not self.got_cmd:
            self.got_cmd = True
            self.get_logger().info("[sim] first wrench setpoint received from mpc_node")

    def on_torque(self, msg):
        self.u[3:6] = np.array(msg.xyz) * T_scaling

    def on_ref(self, msg):
        self.ref = np.array([msg.x, msg.y, msg.z])

    def on_est(self, m, msg):
        if self.started is not None:
            t = msg.twist.twist
            self.est[m].append([time.time() - self.started, t.linear.x, t.linear.y, t.linear.z,
                                t.angular.x, t.angular.y, t.angular.z])

    def f(self, x):
        return robot.calculate_disturbed_dynamics(x, self.u, self.fd, self.td)

    def step(self):
        now = time.time()
        h_total = min(now - self.t_last, 0.1)
        self.t_last = now
        if self.got_cmd and self.started is None:
            time.sleep(1.0)  # let the controller settle at the initial pose
            self.pub_start.publish(Bool(data=True))
            self.started = time.time()
            self.t_last = self.started
            self.get_logger().info(f"[sim] start sent; plan duration {T_plan:.1f} s")
            return
        if self.started is not None:
            nsub = max(1, int(np.ceil(h_total / 0.005)))
            h = h_total / nsub
            for _ in range(nsub):  # RK4
                k1 = self.f(self.x)
                k2 = self.f(self.x + 0.5 * h * k1)
                k3 = self.f(self.x + 0.5 * h * k2)
                k4 = self.f(self.x + h * k3)
                self.x = self.x + h / 6 * (k1 + 2 * k2 + 2 * k3 + k4)
                self.x[3:7] /= np.linalg.norm(self.x[3:7])
            t = now - self.started
            self.log.append(np.hstack(([t], self.x, self.u,
                                       self.ref if self.ref is not None else np.full(3, np.nan))))
            if t > T_plan + args.extra:
                self.done = True
        self.publish_state()

    def publish_state(self):
        ts = int(self.get_clock().now().nanoseconds / 1000)
        st = VehicleStatus()
        st.timestamp = ts
        st.nav_state = OFFBOARD
        self.pub_status.publish(st)
        q = R.from_quat(self.x[3:7], scalar_first=True)
        p, v_w = self.x[0:3], q.apply(self.x[7:10])
        if args.model == "atmos":
            q = Q_PX4 * q
            p, v_w = Q_PX4.apply(p), Q_PX4.apply(v_w)
        att = VehicleAttitude()
        att.timestamp = ts
        att.q = q.as_quat(scalar_first=True).astype(np.float32)
        self.pub_att.publish(att)
        w = VehicleAngularVelocity()
        w.timestamp = ts
        w.xyz = self.x[10:13].astype(np.float32)
        self.pub_w.publish(w)
        lp = VehicleLocalPosition()
        lp.timestamp = ts
        lp.x, lp.y, lp.z = float(p[0]), float(p[1]), float(p[2])
        lp.vx, lp.vy, lp.vz = float(v_w[0]), float(v_w[1]), float(v_w[2])
        self.pub_pos.publish(lp)


def stl_rho_executed(log):
    """STL robustness of the executed path on the upstream paper2D spec (exp_1 only)."""
    from check_plans import get_spec, rho
    ns = get_spec("paper2D")
    t_scale = 1.5 / float(plan["dt"])          # BlueROV plan is time-scaled
    times = ns["t_sp"] if "t_sp" in ns else np.linspace(0, 49 * 1.5, 50)
    t_exec = log[:, 0] * t_scale
    X = np.zeros((len(times), 12))
    for i, tp in enumerate(times):
        k = min(np.searchsorted(t_exec, tp), len(t_exec) - 1)
        xk = log[k, 1:14]
        q = R.from_quat(xk[3:7], scalar_first=True)
        X[i, 0:3] = xk[0:3] - offset
        X[i, 3:6] = q.as_euler("xyz")
        X[i, 6:9] = q.apply(xk[7:10]) / t_scale
        X[i, 9:12] = xk[10:13] / t_scale
    return rho(ns["spec"].phi, X, times)


def main():
    rclpy.init(args=sys.argv)
    node = Sim()
    t_wall = time.time()
    while rclpy.ok() and not node.done:
        rclpy.spin_once(node, timeout_sec=0.05)
        if node.started is None and time.time() - t_wall > 300:
            print("[sim] RESULT: FAIL (no wrench setpoint from mpc_node within 300 s)")
            sys.exit(1)
    log = np.array(node.log)
    os.makedirs(args.out, exist_ok=True)
    np.savetxt(f"{args.out}/{args.model}_{args.experiment}_log.csv", log, delimiter=",",
               header="t,p(3),q(4),v_body(3),w(3),u(6),p_ref(3)")
    t = log[:, 0]
    mission = t <= T_plan
    # tracking error vs the plan evaluated at the same time (independent of mpc_node)
    p_ref = np.array([get_reference_trajectory(ti, traj, order="xyz")[0:3] for ti in t]) + offset
    q_ref = np.array([get_reference_trajectory(ti, traj, order="xyz")[3:7] for ti in t])
    e_p = np.linalg.norm(log[:, 1:4] - p_ref, axis=1)
    e_q = np.array([(R.from_quat(a, scalar_first=True).inv() * R.from_quat(b, scalar_first=True)).magnitude()
                    for a, b in zip(log[:, 4:8], q_ref)])
    rate = node.n_cmd / max(t[-1], 1e-6)
    print(f"[sim] model={args.model} experiment={args.experiment} plan_dt={float(plan['dt']):.4f} "
          f"plan_duration={T_plan:.1f}s simulated={t[-1]:.1f}s, wrench setpoints received at {rate:.1f} Hz")
    print(f"[sim] injected disturbance fd={args.fd} N (inertial) td={args.td} Nm")
    print(f"[sim] position tracking error during mission: RMS {np.sqrt(np.mean(e_p[mission]**2)):.3f} m, "
          f"max {np.max(e_p[mission]):.3f} m; final {e_p[-1]:.3f} m")
    print(f"[sim] attitude tracking error during mission: RMS {np.degrees(np.sqrt(np.mean(e_q[mission]**2))):.2f} deg, "
          f"max {np.degrees(np.max(e_q[mission])):.2f} deg")
    umax = np.max(np.abs(log[:, 14:20]), axis=0)
    print(f"[sim] max |applied wrench| F=({umax[0]:.2f},{umax[1]:.2f},{umax[2]:.2f}) N, "
          f"T=({umax[3]:.3f},{umax[4]:.3f},{umax[5]:.3f}) Nm")
    D_sp = FreeFlyer().D.upper_bounds
    for m in (args.model, other):
        E = np.array(node.est[m])
        if len(E) == 0:
            print(f"[sim] no {m} disturbance estimates received")
            continue
        sel = (E[:, 0] > 5.0) & (E[:, 0] <= T_plan)
        mean = E[sel, 1:].mean(axis=0)
        mx = np.abs(E[sel, 1:]).max(axis=0)
        print(f"[sim] EKF estimate '{m}/disturbance_estimate' (t in [5, {T_plan:.0f}] s): mean F=({mean[0]:.3f},"
              f"{mean[1]:.3f},{mean[2]:.3f}) N T=({mean[3]:.4f},{mean[4]:.4f},{mean[5]:.4f}) Nm; "
              f"max |F|xy=({mx[0]:.3f},{mx[1]:.3f}) N")
        D_m = (FreeFlyer() if m == "atmos" else BlueROV()).D.upper_bounds
        Fxy = np.max(np.abs(E[sel, 1:3]))
        Tz = np.max(np.abs(E[sel, 6]))
        rate_e = len(E) / max(E[-1, 0], 1e-6)
        within = Fxy <= alpha * D_m[0] and Tz <= alpha * D_m[5]
        print(f"[sim]   vs alpha*D_{m}: |F_x|,|F_y| <= {alpha:.3f}*{D_m[0]:.4f} = {alpha*D_m[0]:.4f} N, "
              f"|T_z| <= {alpha*D_m[5]:.4f} Nm -> max estimated {Fxy:.4f} N, {Tz:.4f} Nm: "
              f"{'WITHIN bound' if within else 'EXCEEDS bound'} (estimates at {rate_e:.1f} Hz, EKF assumes 50 Hz)")
    if args.experiment == "exp_1":
        try:
            r = stl_rho_executed(log)
            print(f"[sim] STL spatial robustness of the executed path (paper2D spec, offset removed): rho = {r:.4f} "
                  f"({'satisfied' if r >= 0 else 'violated'})")
        except Exception as e:  # noqa: BLE001
            print(f"[sim] could not evaluate STL robustness: {e}")
    ok = np.sqrt(np.mean(e_p[mission] ** 2)) < 0.25 and rate > 5
    print(f"[sim] RESULT: {'PASS' if ok else 'FAIL'}")
    node.destroy_node()
    rclpy.shutdown()
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
