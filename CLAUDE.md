# CLAUDE.md

## What this is

Code for "Validation of Space Robotics in Underwater Environments via Disturbance Robustness
Equivalency" (Verhagen, Krantz et al., KTH, ICRA 2026). A space mission is written as a
Signal Temporal Logic (STL) specification; a MILP (Gurobi) plans the space-robot trajectory
that maximises the *disturbance robustness degree* alpha (how much the disturbance set D can be
scaled while the STL spec stays satisfiable with the shrunk input set U_eff(alpha)). The plan
is checked on the nonlinear free-flyer model (CasADi/IPOPT), mapped to a BlueROV2 Heavy by
feedback equivalence, and time-scaled (Eq. 15) so the underwater plan has the same alpha.
A ROS 2 node runs an acados MPC (space model, optionally feedback-equivalent for the BlueROV)
with an EKF wrench-disturbance estimator; the estimates are compared to alpha*D.

## Layout

- `space_validation/` (ament_python package, ROS 2 Humble)
  - `Planning/main.py` - planner (scenario `paper2D` = exp_1, `paper3D` = exp_2). Writes
    `Planning/solutions/*.npz`, then `bezier_fitting` writes `*_solution_bezier.npz`.
    `Planning/solutions/exp_1`, `exp_2` hold the authors' plans used by the controller.
  - `Utilities/` - `stl.py` (MILP encoding of quantitative STL), `Robots.py`
    (LinearFreeFlyer6DoF, FreeFlyer), `sets.py`, `beziers.py`, `get_reference_trajectory.py`;
    `Utilities/smarc_modelling` is a git submodule (BlueROV model; `.gitmodules` uses an
    `git@` URL - clone over https, commit c3f853a).
  - `Control/mpc_node.py` - ROS 2 node (px4_msgs in/out, `/space_validation/start` to start the
    mission); `controllers/mpc_wrench.py` (acados MPC, space or BlueROV model),
    `controllers/mpc_fbl_wrench.py` (space-model MPC + feedback equivalence to BlueROV),
    `estimators/ekf_wrench_estimator.py`, `models/` (acados models).
  - `launch/` - `sitl.launch.py`/`hw.launch.py` (PX4 + micro-ROS), `space_mpc.launch.py`,
    `subsea_mpc.launch.py`.
  - `tests/`, `Planning/tests/`, `Control/estimators/tests/` - plain scripts, not pytest.
- `environment.yml` - full Anaconda dump of the authors' planner env (py3.10, numpy 2.0);
  gurobipy and casadi are not in it.

## Build / run (native)

Planner: Python 3.10 + numpy/scipy>=1.14/matplotlib/casadi/gurobipy/pypolycontain;
`python3 -m space_validation.Planning.main` from the repo root. Needs a Gurobi licence for
the paper-size problems (the pip size-limited licence is too small, see below).
Control: ROS 2 Humble, acados + acados_template, px4_msgs; `colcon build --symlink-install`,
`ros2 launch space_validation space_mpc.launch.py` / `subsea_mpc.launch.py` with PX4 SITL
or hardware.

## Docker (replication)

`Dockerfile` (root): ros:humble + acados v0.5.3 (built from source, -j3) + px4_msgs
release/1.16 + this package (colcon) + smarc_modelling submodule over https.

    docker build --progress=plain -t osrr/discower__space_validation:demo .
    docker run --rm --cpus=3 -e ROS_DOMAIN_ID=354 --name osrr_space_validation \
        osrr/discower__space_validation:demo                 # all parts
    docker run ... osrr/discower__space_validation:demo /ws/src/space_validation/docker/run_demo.bash sim

`docker/`:
- `run_demo.bash {planner|plans|tests|sim|all}` - prints `[demo] RESULT: PASS|FAIL`.
- `planner_run.py` - runs the unmodified `Planning/main.py` from a scratch copy with N/dt/
  scenario substituted and `opt.optimize()` wrapped (prints MILP size, 3 Gurobi threads,
  catches the size-limited-licence error). Paper-size problems exceed the pip licence
  (2000 vars / 2000 constraints, general constraints apparently counted too: paper2D N=50 has
  4444 vars / 4490 lin + 653 general constrs; N=20 is refused, N=19 / dt=4.0833 solves).
  gurobipy 13.0.3 is pinned because the bundled licence of 12.0.3 expired 2026-11-23.
- `check_plans.py` - verifies the bundled exp_1/exp_2 plans: equal alpha for space and
  underwater plans, STL robustness, U_eff(alpha) feasibility and tightness, time scaling.
- `run_tests.bash` - runs the upstream test scripts headless (xvfb for the TkAgg one).
- `sim_vehicle.py` - headless stand-in for PX4 SITL: integrates FreeFlyer/BlueROV dynamics
  with an injected constant disturbance and talks px4_msgs to the real `mpc_node`; reports
  tracking error, EKF estimates vs alpha*D, STL robustness of the executed path. Runs:
  ATMOS offset-free; BlueROV feedback-equivalent; BlueROV FE + offset-free (informational:
  diverges in this simplified sim, see the replication log).
- `entrypoint.bash` - sources ROS and the workspace, sets FASTRTPS_DEFAULT_PROFILES_FILE.
- `fastdds.xml` - domainIDGain 100 so ROS_DOMAIN_ID=354 (> 232) gives valid UDP ports.

PX4 SITL + Gazebo and the hardware (BlueROV2, ATMOS, motion capture) are not containerised.
