#!/bin/bash
# Runs the upstream test scripts (they are plain scripts, not pytest tests) headless.
# Prints "[tests] <name>: PASS|FAIL (...)" and a summary line.
PKG=/ws/src/space_validation/space_validation
SC=/tmp/sv_tests; rm -rf $SC; mkdir -p $SC
pass=0; fail=0; failed=()
run() {  # name, cwd, timeout, cmd...
  local name=$1 cwd=$2 to=$3; shift 3
  ( cd "$cwd" && timeout "$to" "$@" ) > "$SC/$name.log" 2>&1
  local rc=$?
  if [ $rc -eq 0 ]; then pass=$((pass+1)); echo "[tests] $name: PASS"
  else fail=$((fail+1)); failed+=("$name")
       echo "[tests] $name: FAIL (exit $rc): $(grep -E 'Error|error|Exception' "$SC/$name.log" | tail -1 | cut -c1-200)"; fi
}
export MPLBACKEND=Agg
run test_symbolic_jac        $PKG 300 python3 Control/estimators/tests/test_symbolic_jac.py
run column_space             $PKG 300 python3 tests/column_space.py
run polytopes                $PKG 300 python3 tests/polytopes.py
# test_robots forces the TkAgg backend and ends in a blocking animation plt.show(): (under xvfb it
# never returns) -> neutralise matplotlib.use() so the Agg backend is kept and show() returns
run test_robots              $PKG 600 python3 -c "import matplotlib, runpy; matplotlib.use=lambda *a, **k: None; runpy.run_path('Planning/tests/test_robots.py', run_name='__main__')"
run test_conversion          $PKG 300 python3 Planning/tests/test_conversion.py
run test_differential_flatness $PKG 300 env PYTHONPATH=/ws/src/space_validation:$PKG python3 Planning/tests/test_differential_flatness.py
echo "[tests] summary: $pass passed, $fail failed ${failed[*]}"
for n in test_symbolic_jac test_robots; do echo "--- $n output (tail) ---"; tail -12 $SC/$n.log; done
