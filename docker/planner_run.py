#!/usr/bin/env python3
"""Run the upstream planner (space_validation/Planning/main.py) unmodified on disk,
but executed from a scratch copy of the package with a few textual substitutions:

  * the horizon N / step dt (and the scenario) can be overridden,
  * every `opt.optimize()` call is routed through `_osrr_optimize`, which prints the
    Gurobi model size (variables / linear constraints / general constraints),
    limits Gurobi to 3 threads, and reports a size-limited-licence error cleanly.

Usage:
  planner_run.py --scenario paper2D [--N 50 --dt 1.5] [--size-only]
Prints lines starting with "[planner]".
"""
import argparse
import os
import shutil
import sys
import time

ap = argparse.ArgumentParser()
ap.add_argument("--scenario", default="paper2D", choices=["paper2D", "paper3D"])
ap.add_argument("--N", type=int, default=None)
ap.add_argument("--dt", type=float, default=None)
ap.add_argument("--size-only", action="store_true",
                help="build the Prob.(14) MILP, print its size, try to solve, then stop")
ap.add_argument("--src", default="/ws/src/space_validation/space_validation")
ap.add_argument("--work", default="/tmp/svplan")
args = ap.parse_args()

work_pkg = os.path.join(args.work, "space_validation")
if os.path.exists(args.work):
    shutil.rmtree(args.work)
shutil.copytree(args.src, work_pkg, symlinks=False)
main_py = os.path.join(work_pkg, "Planning", "main.py")
src = open(main_py).read()

def sub(old, new, count=1):
    global src
    assert old in src, f"pattern not found in main.py: {old!r}"
    src = src.replace(old, new, count)

sub("scenario = 'paper2D'\n", f"scenario = '{args.scenario}'\n")
if args.N is not None:
    if args.scenario == "paper2D":
        sub("N = 50          # number of time steps", f"N = {args.N}          # number of time steps")
    else:
        sub("    N = 60\n", f"    N = {args.N}\n")
if args.dt is not None:
    if args.scenario == "paper2D":
        sub("dt = 1.5        # time step size", f"dt = {args.dt}        # time step size")
    else:
        sub("    dt = 1.5\n", f"    dt = {args.dt}\n")
sub("    opt.optimize()\n", "    _osrr_optimize(opt)\n")

import gurobipy as gp  # noqa: E402


class SizeLimited(Exception):
    pass


def _osrr_optimize(opt):
    opt.update()
    opt.setParam("Threads", 3)
    nv, nc, ng = opt.NumVars, opt.NumConstrs, opt.NumGenConstrs
    nb = opt.NumBinVars
    print(f"[planner] MILP size ({args.scenario}, N={N_used()}, dt={dt_used()}): "
          f"vars={nv} (binary={nb}) linear_constrs={nc} general_constrs(min/max/abs)={ng}")
    t = time.time()
    try:
        opt.optimize()
    except gp.GurobiError as e:
        print(f"[planner] Gurobi error {e.errno}: {e}")
        raise SizeLimited(str(e))
    print(f"[planner] Gurobi status={opt.Status} runtime={time.time()-t:.2f}s "
          f"MIP nodes={opt.NodeCount:.0f} (min/max/abs are general constraints, binarised internally by Gurobi)")
    if args.size_only:
        raise SystemExit(0)


ns = {"__name__": "__main__", "__file__": main_py, "_osrr_optimize": _osrr_optimize}
N_used = lambda: ns.get("N")
dt_used = lambda: ns.get("dt")

print(f"[planner] gurobipy {'.'.join(map(str, gp.gurobi.version()))}; GRB_LICENSE_FILE="
      f"{os.environ.get('GRB_LICENSE_FILE', '-')} (no gurobi.lic: pip size-limited licence)")

sys.path.insert(0, args.work)
os.chdir(args.work)
t0 = time.time()
try:
    exec(compile(src, main_py, "exec"), ns)
except SizeLimited:
    print("[planner] RESULT: SIZE_LIMIT (problem exceeds the pip gurobipy size-limited licence)")
    sys.exit(3)
print(f"[planner] full pipeline wall time {time.time()-t0:.1f}s")
alpha = float(ns["alpha"])
rho = ns["spec"].phi.rho.X
print(f"[planner] alpha (disturbance robustness degree, Prob.14) = {alpha:.4f}")
print(f"[planner] spatial robustness rho = {rho:.4f}")
if "dt_uw" in ns:
    dt = ns["dt"]
    print(f"[planner] underwater (BlueROV) time-scaled step dt_uw = {float(ns['dt_uw']):.4f} s "
          f"vs space dt = {dt} s  (ratio {float(ns['dt_uw'])/dt:.3f})")
ok = rho >= 0 and alpha > 0
print(f"[planner] RESULT: {'PASS' if ok else 'FAIL'}")
