#!/usr/bin/env python3
"""Check the motion plans bundled with the repository (Planning/solutions/exp_1, exp_2)
against the paper's claims, without Gurobi:

  * the disturbance-robustness degree alpha is identical for the space (ATMOS / CubeSat)
    and the underwater (BlueROV) plan  -> "disturbance robustness equivalency";
  * the STL spatial robustness rho of the space plan (re-evaluated in numpy on the
    upstream specification, sliced out of Planning/main.py) is >= 0;
  * the planned inputs stay inside the alpha-shrunk input set U_eff(alpha) (Eq. 14 for the
    linear space plan, Eq. 15 for the time-scaled BlueROV plan) and alpha is tight;
  * the BlueROV plan follows the space plan's poses up to delta and is time-scaled by dt_uw/dt.
Prints lines starting with "[plans]".
"""
import os
import sys
import numpy as np

PKG = os.environ.get("SV_PKG", "/ws/src/space_validation/space_validation")
sys.path.insert(0, PKG)
from Utilities.Robots import LinearFreeFlyer6DoF  # noqa: E402
from Utilities.sets import HyperRectangle, Polytope  # noqa: E402
from Utilities.stl import Pred, Spec  # noqa: E402
from Utilities.smarc_modelling.src.smarc_modelling.vehicles.BlueROV import BlueROV  # noqa: E402

main_src = open(os.path.join(PKG, "Planning", "main.py")).read()
spec_src = main_src[main_src.index("### STL Specification"):main_src.index("#! Initial Motion planner")]


def get_spec(scenario):
    ns = dict(np=np, HyperRectangle=HyperRectangle, Polytope=Polytope, Pred=Pred, Spec=Spec,
              LinearFreeFlyer6DoF=LinearFreeFlyer6DoF, N=50, dt=1.5, t0=0, tf=49 * 1.5)
    exec(spec_src.replace("scenario = 'paper2D'\n", f"scenario = '{scenario}'\n", 1), ns)
    return ns


def rho(pred, x, times):
    """Quantitative STL semantics, same as Utilities/stl.py but evaluated numerically."""
    t = pred.type
    if t == "MU":
        P = pred.preds[0]
        z = x[:, pred.dims]
        return np.min(P.b[None, :] - z @ P.H.T, axis=1)           # per time step
    if t == "NEG":
        return -rho(pred.preds[0], x, times)
    if t in ("G", "F"):
        r = rho(pred.preds[0], x, times)
        m = (times >= pred.I[0]) & (times <= pred.I[1])
        return (np.min if t == "G" else np.max)(r[m])
    if t in ("AND", "OR"):
        rs = [rho(p, x, times) for p in pred.preds]
        return (min if t == "AND" else max)(rs)
    raise ValueError(t)


def main():
    ok = True
    for exp, scen in (("exp_1", "paper2D"), ("exp_2", "paper3D")):
        d = f"{PKG}/Planning/solutions/{exp}"
        files = {k: np.load(f"{d}/{k}.npz") for k in
                 ("atmos_linear_solution", "atmos_nonlinear_solution", "bluerov_nonlinear_solution",
                  "atmos_solution_bezier", "cubesat_solution_bezier", "bluerov_solution_bezier")}
        alphas = {k: float(v["alpha"]) for k, v in files.items()}
        a = alphas["atmos_linear_solution"]
        same = all(abs(v - a) < 1e-9 for v in alphas.values())
        ok &= same
        print(f"[plans] {exp} ({scen}): alpha = {a:.4f} in all {len(alphas)} plan files "
              f"(space ATMOS/CubeSat and underwater BlueROV): {'EQUAL' if same else alphas}")

        ns = get_spec(scen)
        lin = files["atmos_linear_solution"]
        x, u, times = lin["x"], lin["u"], lin["times"]
        r = rho(ns["spec"].phi, x, times)
        ok &= r >= -1e-6
        print(f"[plans] {exp}: STL spatial robustness of the space plan rho = {r:.4f} "
              f"({'satisfied' if r >= -1e-6 else 'VIOLATED'}), horizon N={len(times)}, dt={float(lin['dt'])}")

        robot = ns["sp_robot"]
        U = robot.calculate_U_effective(np.zeros(13), a)
        slack = np.min(U.b[None, :] - u @ U.H.T)
        U2 = robot.calculate_U_effective(np.zeros(13), 1.05 * a)
        slack2 = np.min(U2.b[None, :] - u @ U2.H.T)
        ok &= slack >= -1e-5
        print(f"[plans] {exp}: space plan inputs in U_eff(alpha): min slack {slack:.2e} "
              f"(>= 0 -> feasible); with 1.05*alpha min slack {slack2:.2e} "
              f"({'alpha is tight' if slack2 < 0 else 'alpha not tight'})")
        print(f"[plans] {exp}: disturbance set D (space, planner): |F| <= {robot.D.upper_bounds[0]:.4f} N, "
              f"|Tz| <= {robot.D.upper_bounds[5]:.4f} Nm -> tolerated alpha*D: |F| <= {a*robot.D.upper_bounds[0]:.4f} N")

        uw = files["bluerov_nonlinear_solution"]
        ff = files["atmos_nonlinear_solution"]
        rov = BlueROV()
        viol = 0.0
        for i in range(uw["u"].shape[0]):
            Ue = rov.calculate_U_effective(uw["x"][i], a)
            lb, ub = np.asarray(Ue.lower_bounds).ravel(), np.asarray(Ue.upper_bounds).ravel()
            viol = max(viol, np.max(lb - uw["u"][i]), np.max(uw["u"][i] - ub))
        dpos = np.max(np.abs(uw["x"][:, 0:3] - ff["x"][:, 0:3]))
        dq = np.max(np.abs(uw["x"][:, 3:7] - ff["x"][:, 3:7]))
        ratio = float(uw["dt"]) / float(ff["dt"])
        ok &= viol < 1e-3
        print(f"[plans] {exp}: BlueROV plan: max input violation of U_eff(alpha) = {viol:.2e}; "
              f"max |p_uw - p_space| = {dpos:.4f} m, max |q_uw - q_space| = {dq:.4f}; "
              f"time scaling dt_uw/dt = {float(uw['dt']):.4f}/{float(ff['dt'])} = {ratio:.3f} "
              f"(mission duration {float(uw['dt'])*(len(uw['x'])-1):.1f} s vs {float(ff['dt'])*(len(ff['x'])-1):.1f} s)")
        print(f"[plans] {exp}: underwater disturbance set D: |F| <= {rov.D.upper_bounds[0]} N, |T| <= "
              f"{rov.D.upper_bounds[3]} Nm -> tolerated alpha*D: |F| <= {a*rov.D.upper_bounds[0]:.2f} N")

    print(f"[plans] RESULT: {'PASS' if ok else 'FAIL'}")


if __name__ == "__main__":
    main()
