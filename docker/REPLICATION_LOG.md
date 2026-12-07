---
venue: ICRA
year: 2026
repo: DISCOWER__space_validation
url: https://github.com/DISCOWER/space_validation
commit: cd4b326
paper: Validation of Space Robotics in Underwater Environments via Disturbance Robustness Equivalency
languages: Python
ros: ROS 2 Humble
upstream_docker: none
replication_files: CLAUDE.md, Dockerfile, docker/entrypoint.bash, docker/fastdds.xml, docker/run_demo.bash, docker/planner_run.py, docker/check_plans.py, docker/run_tests.bash, docker/sim_vehicle.py
base_image: ros:humble
gpu_required: "no"
data: bundled (authors' plans in Planning/solutions/exp_1, exp_2)
demo: "STL/MILP planner (paper size vs pip Gurobi size limit, reduced horizon run), check of bundled space/underwater plans, upstream test scripts, upstream mpc_node + EKF in closed loop with a simulated ATMOS/BlueROV"
run_command: docker build -t osrr/discower__space_validation:demo . && docker run --rm --cpus=3 -e ROS_DOMAIN_ID=354 osrr/discower__space_validation:demo
result: partial
result_detail: "paper-size MILPs exceed the pip Gurobi licence (4444 vars/4490+653 constrs; 9064/9990+1093); reduced N=19 planner: alpha=1.42, rho=0.25; bundled plans: alpha 1.31/1.61 equal space vs underwater, rho>=0, alpha tight; tests 4/6 (2 need missing npz); ATMOS MPC+EKF sim: RMS 0.02-0.08 m, rho 0.16-0.22, EKF ~ injected; BlueROV feedback-equivalence runs diverge under host load"
fixes: smarc_modelling submodule cloned over https at pinned commit; gurobipy 13.0.3 (12.0.3's bundled licence expired 2026-11-23); acados v0.5.3 built from source with tera_renderer v0.2.0; px4_msgs release/1.16; Fast DDS domainIDGain 100 for ROS_DOMAIN_ID 354; test_robots run with matplotlib.use neutralised (TkAgg + blocking animation); PYTHONPATH for test_differential_flatness
image_size: 2.4 GB
build_minutes: 16
work_minutes: 105
date: "2026-12-07"
---

## Summary

The paper's code has two parts: (1) a Signal Temporal Logic (STL) mixed-integer planner
(Gurobi) that maximises the disturbance robustness degree alpha for a space mission and
transfers the plan to an underwater robot (BlueROV2) with the same alpha, and (2) an acados MPC
ROS 2 node with an EKF wrench-disturbance estimator. The Docker image (ROS 2 Humble, acados
v0.5.3, px4_msgs, gurobipy) builds and runs headless on CPU. What works and what doesn't:

- **Planner:** the paper-size problems cannot be solved with the no-registration pip Gurobi
  licence. The 2D mission needs 4444 variables, 4490 linear constraints and 653 general
  constraints; the 3D mission needs 9064 variables, 9990 constraints and 1093 general
  constraints. The licence limit is 2000. The upstream `main.py`, run unchanged at a reduced
  horizon (N=19 instead of 50, dt=4.08 s, same 73.5 s mission), solves the whole pipeline
  (Eq. 14 MILP, nonlinear check, feedback equivalence, Eq. 15 time scaling): alpha = 1.42 and
  spatial robustness rho = 0.25 (paper: alpha = 1.31, rho = 0.25).
- **Bundled plans:** the authors' plans confirm the paper's equivalency claim. alpha is
  identical in all space (ATMOS/CubeSat) and underwater (BlueROV) plan files: 1.3099 for exp_1
  and 1.6109 for exp_2, matching the paper's 1.31 and 1.61. The plans satisfy the STL
  specification, the inputs lie inside U_eff(alpha), and alpha is tight.
- **Upstream test scripts:** 4 of 6 run. The other 2 load `.npz` files that are not in the
  repository.
- **Closed loop:** the upstream `mpc_node` runs against a simple simulated vehicle that uses the
  repository's own dynamics models. It tracks the ATMOS plan with offset-free MPC and the EKF
  recovers the injected disturbance. The BlueROV feedback-equivalence runs diverge in this
  simulation under host load (details below).
- **Not reproducible:** the hardware experiments (BlueROV2, ATMOS, motion capture) and the
  PX4 SITL/Gazebo setup were not attempted.

## Repository

- ROS 2 ament_python package `space_validation/`:
  - `Planning/main.py`: planner, scenarios `paper2D` (exp_1) and `paper3D` (exp_2).
  - `Utilities/`: STL encoding, robot models, sets, Bezier curves.
  - `Control/`: `mpc_node.py`, `controllers/mpc_wrench.py`, `controllers/mpc_fbl_wrench.py`,
    `estimators/ekf_wrench_estimator.py`, acados models.
  - `launch/`, test scripts.
- Submodule `Utilities/smarc_modelling` (BlueROV model) points to a `git@` URL.
- `environment.yml` is a full Anaconda dump (Python 3.10, numpy 2.0). It does not list gurobipy
  or casadi.
- The package depends on px4_msgs (also mpc_msgs and px4_offboard, which are not needed by the
  node). No Dockerfile.
- The authors' plans are bundled in `Planning/solutions/exp_1` and `exp_2`.

## Steps

1. **Read the code.** Read the README, `main.py`, the controllers, the EKF and the launch
   files. Wrote `CLAUDE.md`.
2. **Dockerfile.** Base `ros:humble`, then:
   - pip: numpy 1.26.4 (ROS Humble's rclpy needs numpy 1.x), scipy 1.15.1 (needed for
     `scalar_first`), matplotlib 3.10.5, casadi 3.6.7, pypolycontain, cvxpy, pandas;
   - acados v0.5.3 from source (`make -j3`, qpOASES on), `acados_template`, and the
     tera_renderer v0.2.0 binary;
   - px4_msgs release/1.16, built with colcon and 3 make jobs;
   - smarc_modelling cloned over https at the pinned commit c3f853a;
   - `colcon build --symlink-install`.

   The first build took 13 min. acados warns "Full featured acados requires CasADi >= 3.7";
   this is harmless.
3. **Gurobi licence.** gurobipy 12.0.3 failed with `GurobiError: License expired 2026-11-23`:
   the size-limited licence bundled in each pip release has an expiry date. gurobipy 13.0.3
   ships "Restricted license ... expires 2027-11-29" and works; 14.0.0 has no wheel for
   Python 3.10. No registration and no licence file were used. Changing the pip line
   invalidated the cache and forced a full rebuild (about 13 min).
4. **Planner (`docker/planner_run.py`).** The script runs the upstream `main.py` from a scratch
   copy. It substitutes N, dt and the scenario as text and routes `opt.optimize()` through a
   wrapper. The wrapper prints the model size, sets Threads=3 and catches Gurobi error 10010.

   | Problem | N | Variables | Linear constraints | General constraints (min/max/abs) | Licence |
   |---|---|---|---|---|---|
   | paper2D (paper size) | 50 | 4444 | 4490 | 653 | `Model too large for size-limited license` |
   | paper3D (paper size) | 60 | 9064 | 9990 | 1093 | refused |
   | paper2D, reduced | 22 | 1952 | 1970 | 289 | refused |
   | paper2D, reduced | 20 | 1774 | 1790 | 263 | refused |
   | paper2D, reduced | 19 | 1685 | 1700 | 250 | solves, 0.4 s |

   So the effective limit appears to count general constraints together with linear ones
   (2053 is refused, 1950 is accepted). N=19 with dt=4.0833 keeps tf = 73.5 s and keeps a
   sample inside every STL time window. The whole upstream pipeline runs in about 9 s.
5. **Bundled plans (`docker/check_plans.py`).** The script re-evaluates the quantitative STL
   semantics in numpy, using the specification sliced from `main.py`. It also checks the
   inputs against `U_eff(alpha)`, U_eff(1.05·alpha), the BlueROV U_eff, and the time scaling.
6. **Upstream test scripts.** They are plain scripts, not pytest:
   - `test_robots` forces TkAgg and ends in a blocking animation; it timed out at 600 s under
     xvfb. It passes when run with `matplotlib.use` neutralised (Agg backend).
   - `test_differential_flatness` needed both `/ws/src/space_validation` and the package
     directory on PYTHONPATH. It then fails on the missing `sp_solution_nl.npz`.
   - `test_conversion` fails on the missing `atmos_solution.npz`.
7. **Closed loop (`docker/sim_vehicle.py`).**
   - The first try failed with Fast DDS "Calculated port number is too high" because
     ROS_DOMAIN_ID 354 is above 232. Fixed with `docker/fastdds.xml` (domainIDGain 100).
   - The next failure was `InvalidParameterTypeException` on the offsets: integer values were
     passed where the node expects floats.
   - The sim node integrates FreeFlyer or BlueROV disturbed dynamics with RK4 at 200 Hz in wall
     clock time. It publishes PX4 status, attitude, rates and position (with the ATMOS
     Rz(±90°) convention of `mpc_node`), un-normalises the thrust and torque setpoints, and
     sends `/space_validation/start`.
8. **BlueROV debugging runs** (load about 6, no injected disturbance):

   | Configuration | Result |
   |---|---|
   | BlueROV MPC alone | RMS 0.007 m, rho 0.24, PASS |
   | Feedback equivalence (FE), no offset-free (OF) | RMS 0.013 m, PASS |
   | FE + OF (paper's underwater configuration) | diverges after about 13 s, at the first large yaw manoeuvre |

   In the BlueROV runs the EKF timers ran at 13–20 Hz instead of the 50 Hz the filter assumes
   (dt=0.02). The node is single-threaded Python, and the FBL MPC also rolls out
   `fbl_sp_to_uw` over the 30-step horizon. This dt mismatch biases the disturbance estimate,
   which is fed back through offset-free MPC. That is a likely cause of the divergence, but it
   was not proven.

   A run with feedback equivalence and a 3 N / 0.5 Nm underwater disturbance (no OF) also
   diverged. That disturbance is larger than the space controller's force authority
   (F_lim = 1.87 N), so this outcome is expected. The final demo uses 0.4 N / 0.005 Nm instead.

## Result

Final `docker run` (default command), 247 s wall time. Host load: 7.6 at start, 12.7 at end.
```
[planner] MILP size (paper2D, N=50, dt=1.5): vars=4444 (binary=0) linear_constrs=4490 general_constrs(min/max/abs)=653
[planner] Gurobi error 10010: Model too large for size-limited license; visit https://gurobi.com/unrestricted for more information
[planner] MILP size (paper3D, N=60, dt=1.5): vars=9064 (binary=0) linear_constrs=9990 general_constrs(min/max/abs)=1093
[planner] Gurobi error 10010: Model too large for size-limited license ...
[planner] MILP size (paper2D, N=19, dt=4.0833): vars=1685 (binary=0) linear_constrs=1700 general_constrs(min/max/abs)=250
[planner] Gurobi status=2 runtime=0.42s MIP nodes=2252
[planner] alpha (disturbance robustness degree, Prob.14) = 1.4234
[planner] spatial robustness rho = 0.2500
[planner] underwater (BlueROV) time-scaled step dt_uw = 1.6746 s vs space dt = 4.0833 s  (ratio 0.410)
[planner] RESULT: PASS
[plans] exp_1 (paper2D): alpha = 1.3099 in all 6 plan files (space ATMOS/CubeSat and underwater BlueROV): EQUAL
[plans] exp_1: STL spatial robustness of the space plan rho = 0.2500 (satisfied), horizon N=50, dt=1.5
[plans] exp_1: space plan inputs in U_eff(alpha): min slack 0.00e+00 (>= 0 -> feasible); with 1.05*alpha min slack -3.96e-02 (alpha is tight)
[plans] exp_1: BlueROV plan: max input violation of U_eff(alpha) = 0.00e+00; max |p_uw - p_space| = 0.0017 m ...; time scaling dt_uw/dt = 0.9513/1.5 = 0.634 (mission duration 46.6 s vs 73.5 s)
[plans] exp_2 (paper3D): alpha = 1.6109 in all 6 plan files ...: EQUAL
[plans] exp_2: STL spatial robustness of the space plan rho = 0.0218 (satisfied), horizon N=60, dt=1.5
[plans] exp_2: ... with 1.05*alpha min slack -4.87e-02 (alpha is tight)
[plans] exp_2: BlueROV plan: ... max |p_uw - p_space| = 0.0105 m ...; time scaling dt_uw/dt = 1.3888/1.5 = 0.926 (mission duration 81.9 s vs 88.5 s)
[plans] RESULT: PASS
[tests] summary: 4 passed, 2 failed test_conversion test_differential_flatness
=== Closed loop: mpc_node (model=atmos, feedback_equivalence=false, offset_free=true, exp_1), disturbance fd=[0.30 -0.20 0.0] td=[0 0 0.005]
[sim] position tracking error during mission: RMS 0.076 m, max 0.153 m; final 0.034 m
[sim] attitude tracking error during mission: RMS 0.66 deg, max 1.60 deg
[sim] EKF estimate 'atmos/disturbance_estimate' (t in [5, 74] s): mean F=(0.527,-0.113,-0.000) N T=(0.0000,-0.0000,0.0027) Nm; max |F|xy=(1.043,0.338) N
[sim]   vs alpha*D_atmos: ... <= 0.7922 N ... -> max estimated 1.0429 N: EXCEEDS bound (estimates at 12.9 Hz, EKF assumes 50 Hz)
[sim] STL spatial robustness of the executed path (paper2D spec, offset removed): rho = 0.1588 (satisfied)
[sim] RESULT: PASS
=== Closed loop: model=bluerov, feedback_equivalence=true, offset_free=false, fd=[0.40 -0.30 0.0] td=[0 0 0.005]
[sim] position tracking error during mission: RMS 3.038 m, max 3.752 m; ...  rho = -3.4499 (violated)
[sim] RESULT: FAIL
=== Closed loop: model=bluerov, feedback_equivalence=true, offset_free=true, no disturbance (informational)
[sim] position tracking error during mission: RMS 1.748 m ... rho = -1.7519 (violated)
[sim] RESULT: FAIL
[demo] RESULT: FAIL
```
An earlier full run at lower load (7.1) gave better ATMOS numbers: RMS 0.022 m, max 0.043 m;
EKF mean estimate F = (0.337, -0.174) N and T_z = 0.0048 Nm against an injected
(0.30, -0.20) N and 0.005 Nm; max estimate 0.50 N, within alpha·D = 0.79 N; rho = 0.218; EKF
updates at 31.7 Hz.

Comparison with the paper (arXiv 2603.00628):
- **alpha:** the bundled plans give 1.31 and 1.61 with space and underwater equal, matching the
  paper's 1.31 and 1.61.
- **Spatial robustness rho:** the bundled exp_1 plan gives 0.25, as in the paper's planar
  figures. The bundled exp_2 plan evaluates to 0.022, against 0.19 in the paper's figures.
- **Underwater time scaling:** the bundled exp_1 plan is 46.6 s against 73.5 s (1.58×). The
  paper reports 75 s to 65.5 s (1.15×). The bundled exp_2 plan is 81.9 s against 88.5 s; the
  paper reports 90 s to 80.4 s. The bundled files apparently come from a different planner run
  than the one in the paper.
- **Space-robot tracking:** the simulated ATMOS tracking error (max 0.04–0.15 m) is comparable
  to the paper's maximal deviation of 0.10 m (≤ rho = 0.25).

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/DISCOWER__space_validation.git
cd DISCOWER__space_validation
docker build --progress=plain -t osrr/discower__space_validation:demo .
docker run --rm --cpus=3 -e ROS_DOMAIN_ID=354 --name osrr_space_validation osrr/discower__space_validation:demo
# individual parts:
docker run --rm --cpus=3 -e ROS_DOMAIN_ID=354 osrr/discower__space_validation:demo /ws/src/space_validation/docker/run_demo.bash planner   # or plans | tests | sim
# reduced-horizon planner with another horizon:
docker run --rm --cpus=3 -e PLAN_N=18 -e PLAN_DT=4.3235 osrr/discower__space_validation:demo /ws/src/space_validation/docker/run_demo.bash planner
```
To run the paper-size planner you need a full Gurobi licence. Mount it and set
`GRB_LICENSE_FILE`, then run `python3 docker/planner_run.py --scenario paper2D` (this was not
done here).

## Limitations / notes

- **Planner at paper size:** not solved, because of the licence limit. The reduced-horizon
  result (alpha = 1.42) is not the paper's plan: the coarser time grid has fewer constraints.
  Its very large underwater speed-up (dt_uw/dt = 0.41) is an artefact of the coarse Euler
  discretisation.
- **Simplified simulation:** no PX4 control allocation, no sensor noise, wall-clock coupling. The
  upstream node is single-threaded Python. On this busy host (load 7–13, capped at 3 CPUs) its
  EKF ran at 13–30 Hz instead of 50 Hz. As a result:
  - the ATMOS results vary between runs;
  - the BlueROV feedback-equivalence runs (and feedback equivalence plus offset-free, the
    paper's underwater configuration) diverged in this simulation, although feedback
    equivalence without a disturbance tracked to 0.013 m in a run at lower load.

  Whether the divergence is a timing artefact or a real issue could not be settled within the
  time box. PX4 SITL + Gazebo was not attempted.
- **Missing data:** `test_conversion` and `test_differential_flatness` reference `.npz` files that
  are not in the repository.
- **Hardware:** the BlueROV2, ATMOS and Basilisk CubeSat experiments cannot be reproduced.
- **Compute:** CPU only. The GPU is not used.
