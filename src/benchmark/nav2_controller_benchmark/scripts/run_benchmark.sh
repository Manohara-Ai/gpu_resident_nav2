#!/usr/bin/env bash
# The one entry point for benchmarking a Nav2 controller. For every run it launches the
# sim headless (no Gazebo GUI, no RViz), drives the goal sequence, saves a JSON to
# results/ and shuts the sim down. Controller parameters are static, so each distinct
# configuration gets a fresh sim.
#
#   source ~/Projects/gpu_nav2/install/setup.bash
#   run_benchmark.sh LABEL [options] [client options]
#
# Options
#   --set   KEY=VALUE        override a parameter for every run (repeatable)
#   --sweep KEY=V1,V2,...    one run per value; several --sweep flags form a grid
#   --plugin PLUGIN          shortcut for --set FollowPath.plugin=PLUGIN
#   --repeat N               repeat every run N times (default 1)
#   --out DIR                results directory (default: results)
#   anything else            passed to the goal runner: --loops N --timeout S --goals FILE ...
#
# KEY is a dotted path under controller_server (e.g. FollowPath.batch_size); start it with
# another node's name to reach that node (e.g. local_costmap.local_costmap.resolution).
# Base params: $PARAMS_FILE if set, else the tb3_nav2_sim default.
#
# Examples
#   run_benchmark.sh stock_mppi --loops 3                                  # single run
#   run_benchmark.sh mppi --sweep FollowPath.batch_size=2000,10000,20000 --loops 3 --repeat 2
#   run_benchmark.sh mppi --set FollowPath.time_steps=112 --sweep FollowPath.batch_size=2000,10000
#   run_benchmark.sh gpu_mppi --plugin gpu_mppi_controller::GpuMPPI --sweep FollowPath.batch_size=10000,100000
set -uo pipefail

if [ $# -lt 1 ] || [[ "$1" == -* ]]; then
  sed -n '2,/^set -uo/p' "$0" | sed '$d' | sed 's/^# \{0,1\}//'
  exit 1
fi

LABEL="$1"; shift
PLAN=(--label "$LABEL")
CLIENT=()
OUT=results
REPEAT=1
while [ $# -gt 0 ]; do
  case "$1" in
    --set|--sweep) PLAN+=("$1" "$2"); shift 2 ;;
    --plugin)      PLAN+=(--set "FollowPath.plugin=$2"); shift 2 ;;
    --repeat)      REPEAT="$2"; shift 2 ;;
    --out)         OUT="$2"; shift 2 ;;
    *)             CLIENT+=("$1"); shift ;;
  esac
done

BASE="${PARAMS_FILE:-$(ros2 pkg prefix tb3_nav2_sim)/share/tb3_nav2_sim/config/nav2_params.yaml}"
WORK="$(mktemp -d /tmp/nav2_bench.XXXXXX)"
LOGDIR="$OUT/logs"     # one sim log per run, kept for inspection
mkdir -p "$LOGDIR"
FAILED_RUNS=()

mapfile -t RUNS < <(python3 -m nav2_controller_benchmark.plan \
  --base "$BASE" --outdir "$WORK" --repeat "$REPEAT" "${PLAN[@]}")
[ ${#RUNS[@]} -eq 0 ] && { echo "No runs planned (see messages above)."; exit 1; }

# Checks a finished run's sim log: plugins loaded, and for GpuMPPI that the controller
# really read the GPU costmap layer (not the CPU-upload fallback).
verify_run() {
  local label="$1" log="$2" ok=1
  if grep -q "Failed to load library\|Failed to create controller\|Aborting bringup" "$log"; then
    echo "✗ $label: Nav2 bringup failed:"; grep -m3 "Failed to load library\|Failed to create controller\|Aborting bringup" "$log" | sed 's/^/    /'
    ok=0
  elif grep -q "of type gpu_mppi_controller::GpuMPPI" "$log"; then
    grep -q "GpuCostmapLayer: allocated" "$log" || { echo "✗ $label: GPU costmap layer never built a map"; ok=0; }
    grep -q "reading the GPU costmap layer directly" "$log" || { echo "✗ $label: GpuMPPI did not read the GPU layer (CPU fallback)"; ok=0; }
    [ $ok -eq 1 ] && echo "✓ $label: GPU costmap layer -> GpuMPPI, zero copy"
  elif grep -q "of type nav2_mppi_controller::MPPIController" "$log"; then
    echo "✓ $label: stock nav2_mppi_controller"
  else
    echo "? $label: could not tell which controller ran (see $log)"
  fi
  [ $ok -eq 1 ] || FAILED_RUNS+=("$label")
}

LAUNCH_PID=""
stop_sim() {
  [ -z "$LAUNCH_PID" ] && return
  kill -INT -- "-$LAUNCH_PID" 2>/dev/null
  sleep 4
  kill -TERM -- "-$LAUNCH_PID" 2>/dev/null
  pkill -f 'gz sim' 2>/dev/null   # leftover Gazebo processes (affects any gz sim on this machine)
  LAUNCH_PID=""
}
trap 'stop_sim; rm -rf "$WORK"' EXIT

N=${#RUNS[@]}; i=0
for line in "${RUNS[@]}"; do
  i=$((i + 1))
  RUN_LABEL="${line%%$'\t'*}"
  PARAMS="${line#*$'\t'}"
  [ "$N" -gt 1 ] && { echo; echo "━━━━━━━━━━  run $i/$N: $RUN_LABEL  ━━━━━━━━━━"; }
  LOG="$LOGDIR/${i}_${RUN_LABEL}.log"
  pgrep -f 'gz sim' >/dev/null && { echo "▸ Stopping leftover Gazebo"; pkill -f 'gz sim'; sleep 3; }

  setsid ros2 launch tb3_nav2_sim sim.launch.py gui:=false rviz:=false \
      "params_file:=$PARAMS" > "$LOG" 2>&1 &
  LAUNCH_PID=$!
  echo "▸ Sim launching (pid $LAUNCH_PID), log: $LOG"

  ros2 run nav2_controller_benchmark run_benchmark --label "$RUN_LABEL" --out "$OUT" "${CLIENT[@]}"
  stop_sim
  verify_run "$RUN_LABEL" "$LOG"
  [ "$i" -lt "$N" ] && sleep 5
done

if [ "$N" -gt 1 ]; then
  echo
  ros2 run nav2_controller_benchmark compare_results "$OUT" --prefix "$LABEL"
fi
if [ ${#FAILED_RUNS[@]} -gt 0 ]; then
  echo; echo "✗ Runs with problems (logs in $LOGDIR): ${FAILED_RUNS[*]}"
  exit 2
fi
