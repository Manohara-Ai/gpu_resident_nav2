#!/usr/bin/env bash
# CPU baseline vs GPU
#   cpu_mppi  nav2_params.yaml      stock nav2_mppi_controller + voxel/inflation local costmap
#   gpu_mppi  nav2_params_gpu.yaml  GpuMPPI reading the GPU costmap layer (zero copy)
#
#   run_baseline.sh [options]
#
# Options
#   --batches LIST     batch_size values, comma separated   (default 2000,10000,15000,20000,30000,50000,100000)
#   --loops N          goal-list repetitions per run         (default 1)
#   --repeat N         repeat every run N times              (default 1)
#   --time-steps N     force the same horizon on both sides  (default: each params file's own value,
#                      CPU 56 / GPU 40, so the horizons differ unless you set this)
#   --out DIR          results directory                     (default results/<timestamp>)
#   --cpu-only | --gpu-only
#   --goals FILE       goals YAML passed to the runner
#
# Example
#   src/benchmark/nav2_controller_benchmark/scripts/run_baseline.sh --loops 3 --time-steps 56
set -uo pipefail

BATCHES=2000,10000,15000,20000,30000,50000,100000
LOOPS=1
REPEAT=1
TIME_STEPS=""
OUT=""
DO_CPU=1
DO_GPU=1
CLIENT=()

while [ $# -gt 0 ]; do
  case "$1" in
    --batches)    BATCHES="$2"; shift 2 ;;
    --loops)      LOOPS="$2"; shift 2 ;;
    --repeat)     REPEAT="$2"; shift 2 ;;
    --time-steps) TIME_STEPS="$2"; shift 2 ;;
    --out)        OUT="$2"; shift 2 ;;
    --cpu-only)   DO_GPU=0; shift ;;
    --gpu-only)   DO_CPU=0; shift ;;
    --goals)      CLIENT+=(--goals "$2"); shift 2 ;;
    -h|--help)    sed -n '2,/^set -uo/p' "$0" | sed '$d' | sed 's/^# \{0,1\}//'; exit 0 ;;
    *)            echo "unknown option: $1 (see --help)"; exit 1 ;;
  esac
done

HERE="$(cd "$(dirname "$0")" && pwd)"
WS="$(cd "$HERE/../../../.." && pwd)"            # <ws>/src/benchmark/<pkg>/scripts -> <ws>
cd "$WS" || exit 1
[ -z "$OUT" ] && OUT="results/$(date +%Y%m%d_%H%M%S)"

red()   { printf '\033[31m%s\033[0m\n' "$*"; }
green() { printf '\033[32m%s\033[0m\n' "$*"; }
die()   { red "✗ $*"; exit 1; }

# ---- environment ------------------------------------------------------------------------
set +u
[ -z "${ROS_DISTRO:-}" ] && source /opt/ros/jazzy/setup.bash
[ -f "$WS/install/setup.bash" ] || die "no install/ in $WS (colcon build first)"
source "$WS/install/setup.bash"
set -u

echo "━━━━━━━━━━  preflight  ━━━━━━━━━━"
SHARE="$(ros2 pkg prefix tb3_nav2_sim 2>/dev/null)/share/tb3_nav2_sim/config"
CPU_PARAMS="$SHARE/nav2_params.yaml"
GPU_PARAMS="$SHARE/nav2_params_gpu.yaml"
SRC_CFG="$WS/src/simulation/tb3_nav2_sim/config"

for f in nav2_params.yaml nav2_params_gpu.yaml; do
  [ -f "$SHARE/$f" ] || die "$SHARE/$f missing: run generate_params.sh, then colcon build"
  cmp -s "$SHARE/$f" "$SRC_CFG/$f" || die "installed $f differs from src/: colcon build --packages-select tb3_nav2_sim"
done
green "✓ installed params match src/"

if [ $DO_GPU -eq 1 ]; then
  command -v nvidia-smi >/dev/null && nvidia-smi -L >/dev/null 2>&1 \
    || die "nvidia-smi cannot see a GPU"
  green "✓ GPU: $(nvidia-smi --query-gpu=name,driver_version --format=csv,noheader | head -1)"
  for lib in "$(ros2 pkg prefix gpu_costmap)/lib/libgpu_costmap_layer.so" \
             "$(ros2 pkg prefix gpu_mppi_controller)/lib/libgpu_mppi_controller.so"; do
    [ -f "$lib" ] || die "$lib missing: colcon build --packages-up-to gpu_mppi_controller"
    missing=$(ldd "$lib" | grep "not found")
    [ -z "$missing" ] || die "$(basename "$lib") has unresolved libraries:
$missing"
  done
  green "✓ GPU plugins resolve (cudart: $(ldd "$lib" | awk '/libcudart/{print $3}'))"
fi

if pgrep -f "gz sim|controller_server|rviz2" >/dev/null; then
  echo "▸ Stopping a sim / Nav2 that is still running"
  pkill -INT -f "ros2 launch tb3_nav2_sim" 2>/dev/null; sleep 4
  pkill -f "gz sim" 2>/dev/null; pkill -f "controller_server|planner_server|bt_navigator|rviz2" 2>/dev/null
  sleep 2
fi
pgrep -f "gz sim|controller_server" >/dev/null && die "could not stop the running sim; close it and retry"
green "✓ no sim running"

COMMON=(--sweep "FollowPath.batch_size=$BATCHES" --loops "$LOOPS" --repeat "$REPEAT" --out "$OUT")
[ -n "$TIME_STEPS" ] && COMMON+=(--set "FollowPath.time_steps=$TIME_STEPS")
[ -z "$TIME_STEPS" ] && [ $DO_CPU -eq 1 ] && [ $DO_GPU -eq 1 ] && \
  red "⚠ horizons differ (CPU time_steps 56, GPU 40); pass --time-steps N to match them"

NRUNS=$(( $(tr ',' '\n' <<<"$BATCHES" | grep -c .) * REPEAT * (DO_CPU + DO_GPU) ))
echo "▸ $NRUNS runs (~2-3 min each) -> $OUT"
mkdir -p "$OUT"

STATUS=0
B="$HERE/run_benchmark.sh"
if [ $DO_CPU -eq 1 ]; then
  echo; echo "━━━━━━━━━━  CPU baseline: stock MPPI  ━━━━━━━━━━"
  PARAMS_FILE="$CPU_PARAMS" "$B" cpu_mppi "${COMMON[@]}" "${CLIENT[@]}" || STATUS=1
fi
if [ $DO_GPU -eq 1 ]; then
  echo; echo "━━━━━━━━━━  GPU: costmap layer + GpuMPPI  ━━━━━━━━━━"
  PARAMS_FILE="$GPU_PARAMS" "$B" gpu_mppi "${COMMON[@]}" "${CLIENT[@]}" || STATUS=1
fi

echo; echo "━━━━━━━━━━  CPU vs GPU  ━━━━━━━━━━"
ros2 run nav2_controller_benchmark compare_results "$OUT"
echo
echo "Results: $OUT    Sim logs: $OUT/logs"
[ $STATUS -eq 0 ] && green "✓ all runs verified" || red "✗ some runs had problems (see above and $OUT/logs)"
exit $STATUS
