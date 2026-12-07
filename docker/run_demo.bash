#!/bin/bash
# Headless demo for DISCOWER/space_validation. Usage: run_demo.bash {planner|plans|tests|sim|all}
# Each part prints "[part] RESULT: ..." lines; the final line is "[demo] RESULT: PASS|FAIL".
set -o pipefail
D=/ws/src/space_validation/docker
PART=${1:-all}
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-354} OMP_NUM_THREADS=3 MPLBACKEND=Agg
status=0
echo "[demo] ROS_DOMAIN_ID=$ROS_DOMAIN_ID nproc=$(nproc) load: $(cat /proc/loadavg)"

if [[ $PART == planner || $PART == all ]]; then
  echo "=== [demo] 1a. Planner, paper size (exp_1 'paper2D', N=50, dt=1.5): build MILP of Eq.(14) and try the pip size-limited Gurobi licence"
  python3 $D/planner_run.py --scenario paper2D --size-only 2>&1 | grep -E '^\[planner\]|GurobiError|Error'
  echo "=== [demo] 1b. Planner, paper size (exp_2 'paper3D', N=60, dt=1.5)"
  python3 $D/planner_run.py --scenario paper3D --size-only 2>&1 | grep -E '^\[planner\]|GurobiError|Error'
  echo "=== [demo] 1c. Planner, REDUCED horizon (paper2D, N=${PLAN_N:-19}, dt=${PLAN_DT:-4.0833}; same mission duration), full pipeline Eq.(14) -> nonlinear check -> FBL -> Eq.(15)"
  python3 $D/planner_run.py --scenario paper2D --N ${PLAN_N:-19} --dt ${PLAN_DT:-4.0833} 2>&1 \
     | grep -E '^\[planner\]|Alpha|rho =|delta|dt_uw|Solution not|Status|Error' ; [ ${PIPESTATUS[0]} -eq 0 ] || status=1
fi
if [[ $PART == plans || $PART == all ]]; then
  echo "=== [demo] 2. Bundled paper plans (Planning/solutions/exp_1, exp_2): robustness degree and space/underwater equivalency"
  python3 $D/check_plans.py 2>&1 | grep -E '^\[plans\]|Error' ; [ ${PIPESTATUS[0]} -eq 0 ] || status=1
  python3 $D/check_plans.py 2>/dev/null | grep -q 'RESULT: PASS' || status=1
fi
if [[ $PART == tests || $PART == all ]]; then
  echo "=== [demo] 3. Upstream test scripts"
  bash $D/run_tests.bash
fi
if [[ $PART == sim || $PART == all ]]; then
  # model  FE  OF  fd(3) [N, inertial]  td(3) [Nm]  offset(3) (from launch/*_mpc.launch.py)  gate
  for cfg in "atmos false true 0.30 -0.20 0.0 0.0 0.0 0.005 -0.75 0.0 0.0 gate" \
             "bluerov true false 0.40 -0.30 0.0 0.0 0.0 0.005 1.2 0.0 1.25 gate" \
             "bluerov true true 0.0 0.0 0.0 0.0 0.0 0.0 1.2 0.0 1.25 info"; do
    set -- $cfg
    M=$1; FE=$2; OF=$3; FD="$4 $5 $6"; TD="$7 $8 $9"; OFF="${10} ${11} ${12}"; GATE=${13}
    echo "=== [demo] 4. Closed loop: upstream mpc_node (model=$M, feedback_equivalence=$FE, offset_free=$OF, exp_1) vs simulated $M dynamics, disturbance fd=[$FD] td=[$TD] ($GATE)"
    ros2 run space_validation mpc_node --ros-args -r __ns:=/sim -p model_name:=$M -p experiment:=exp_1 \
       -p offset_free:=$OF -p feedback_equivalence:=$FE -p rate:=20.0 \
       -p x_offset:=${10} -p y_offset:=${11} -p z_offset:=${12} > /tmp/mpc_node_${M}_${FE}_${OF}.log 2>&1 &
    NODE=$!
    python3 $D/sim_vehicle.py --model $M --experiment exp_1 --offset $OFF --fd $FD --td $TD \
       --ros-args -r __ns:=/sim 2>&1 | grep -E '^\[sim\]|Error|Traceback' ; rc=${PIPESTATUS[0]}
    kill -INT $NODE 2>/dev/null; sleep 2; kill -9 $NODE 2>/dev/null; wait $NODE 2>/dev/null
    echo "[sim] mpc_node 'Solver failed' messages: $(grep -c 'Solver failed' /tmp/mpc_node_${M}_${FE}_${OF}.log)"
    if [ $GATE = gate ]; then [ $rc -eq 0 ] || status=1; else echo "[sim] (informational run, not part of the PASS gate; exit $rc)"; fi
  done
fi
echo "[demo] RESULT: $([ $status -eq 0 ] && echo PASS || echo FAIL)"
exit $status
