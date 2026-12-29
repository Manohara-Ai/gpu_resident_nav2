#!/usr/bin/env bash
#
#   demo_gui.sh cpu|gpu [options]
#
# Options
#   --batch N        MPPI rollouts per cycle, both sides            (default 100000)
#   --time-steps N   MPPI horizon, both sides                       (default 56)
#   --samples N      sampled rollouts drawn in RViz, both sides     (default 200, 0 = none)
#   --loops N        times to drive the goal list                   (default 1)
#   --manual         don't drive goals: click "Nav2 Goal" in RViz yourself
#   --no-rviz        Gazebo only (goals are sent by the script)
#   --no-plot        don't open the live rate window
#
# Examples
#   demo_gui.sh cpu                 # robot stutters, loop ~4 Hz, red warnings in the log
#   demo_gui.sh gpu                 # same mission, steady 20 Hz
#   demo_gui.sh cpu --batch 50000   # milder: CPU ~9 Hz
set -uo pipefail

MODE="${1:-}"
[[ "$MODE" == cpu || "$MODE" == gpu ]] || { sed -n '2,/^set -uo/p' "$0" | sed '$d' | sed 's/^# \{0,1\}//'; exit 1; }
shift
BATCH=100000
STEPS=56
SAMPLES=200
VIZ_TIME_STEP=3        # draw every 3rd point of a rollout (stock MPPI's default)
LOOPS=1
MANUAL=0
PLOT=1
RVIZ=true
while [ $# -gt 0 ]; do
  case "$1" in
    --batch)      BATCH="$2"; shift 2 ;;
    --time-steps) STEPS="$2"; shift 2 ;;
    --samples)    SAMPLES="$2"; shift 2 ;;
    --loops)      LOOPS="$2"; shift 2 ;;
    --manual)     MANUAL=1; shift ;;
    --no-rviz)    RVIZ=false; shift ;;
    --no-plot)    PLOT=0; shift ;;
    *) echo "unknown option: $1 (run without arguments for help)"; exit 1 ;;
  esac
done
[ "$RVIZ" == false ] && [ $MANUAL -eq 1 ] && { echo "✗ --manual needs RViz to click goals"; exit 1; }
[ "$RVIZ" == false ] && SAMPLES=0        # nothing would draw them

HERE="$(cd "$(dirname "$0")" && pwd)"
PKG="$(cd "$HERE/../nav2_controller_benchmark" && pwd)"
WS="$(cd "$HERE/../../../.." && pwd)"            # <ws>/src/benchmark/<pkg>/scripts -> <ws>
cd "$WS" || exit 1

set +u
[ -z "${ROS_DISTRO:-}" ] && source /opt/ros/jazzy/setup.bash
[ -f "$WS/install/setup.bash" ] || { echo "no install/ in $WS (colcon build first)"; exit 1; }
source "$WS/install/setup.bash"
set -u

SHARE="$(ros2 pkg prefix tb3_nav2_sim)/share/tb3_nav2_sim/config"
SET=(--set "FollowPath.batch_size=$BATCH" --set "FollowPath.time_steps=$STEPS")
if [ "$MODE" == cpu ]; then
  BASE="$SHARE/nav2_params.yaml"
  TITLE="CPU  ·  stock Nav2 MPPI  ·  K = $BATCH, T = $STEPS"
  if [ "$SAMPLES" -gt 0 ]; then
    # stock MPPI draws every trajectory_step-th rollout -> pick the step that gives $SAMPLES
    TRAJ_STEP=$(( BATCH / SAMPLES )); [ "$TRAJ_STEP" -lt 1 ] && TRAJ_STEP=1
    SET+=(--set "FollowPath.visualize=true"
          --set "FollowPath.TrajectoryVisualizer.trajectory_step=$TRAJ_STEP"
          --set "FollowPath.TrajectoryVisualizer.time_step=$VIZ_TIME_STEP")
  else
    SET+=(--set "FollowPath.visualize=false")
  fi
else
  BASE="$SHARE/nav2_params_gpu.yaml"
  TITLE="GPU  ·  GpuMPPI + GPU costmap  ·  K = $BATCH, T = $STEPS"
  SET+=(--set "FollowPath.viz_samples=$SAMPLES" --set "FollowPath.viz_time_step=$VIZ_TIME_STEP")
  nvidia-smi -L >/dev/null 2>&1 || { echo "✗ nvidia-smi cannot see a GPU"; exit 1; }
fi
[ -f "$BASE" ] || { echo "✗ $BASE missing: run generate_params.sh, then colcon build"; exit 1; }

# Stop anything left from an earlier run (two sims would fight over the same topics)
if pgrep -f "gz sim|nav2_controller/controller_server|rviz2" >/dev/null; then
  echo "▸ Stopping a sim / Nav2 that is still running"
  pkill -INT -f "ros2 launch tb3_nav2_sim" 2>/dev/null; sleep 4
  pkill -f "gz sim" 2>/dev/null; pkill -f "nav2_controller/controller_server|planner_server|bt_navigator|rviz2" 2>/dev/null
  sleep 2
fi

WORK="$(mktemp -d /tmp/nav2_demo.XXXXXX)"
PARAMS="$(python3 -m nav2_controller_benchmark.plan --base "$BASE" --outdir "$WORK" \
            --label "demo_$MODE" "${SET[@]}" 2>/dev/null | cut -f2)"
[ -f "$PARAMS" ] || { echo "✗ could not write the demo params file"; exit 1; }

LAUNCH_ARGS=(gui:=true "rviz:=$RVIZ" "params_file:=$PARAMS")
if [ "$RVIZ" == true ]; then
  RVIZ_BASE="$(ros2 pkg prefix nav2_bringup)/share/nav2_bringup/rviz/nav2_default_view.rviz"
  if python3 "$PKG/make_demo_rviz.py" "$MODE" "$RVIZ_BASE" "$WORK/demo.rviz"; then
    LAUNCH_ARGS+=("rviz_config:=$WORK/demo.rviz")
  else
    echo "! could not build the demo RViz config; using Nav2's default view (add the samples display by hand)"
  fi
fi

OUT="results/demo"
mkdir -p "$OUT/logs"
LOG="$OUT/logs/demo_${MODE}_batch${BATCH}_$(date +%H%M%S).log"

LAUNCH_PID=""; PLOT_PID=""
cleanup() {
  [ -n "$PLOT_PID" ] && kill "$PLOT_PID" 2>/dev/null
  if [ -n "$LAUNCH_PID" ]; then
    kill -INT -- "-$LAUNCH_PID" 2>/dev/null; sleep 4
    kill -TERM -- "-$LAUNCH_PID" 2>/dev/null
    pkill -f 'gz sim' 2>/dev/null
  fi
  rm -rf "$WORK"
}
trap cleanup EXIT
trap 'exit 130' INT

echo "━━━━━━━━━━  $TITLE  ━━━━━━━━━━"
[ "$SAMPLES" -gt 0 ] && echo "▸ RViz draws $SAMPLES of the $BATCH sampled rollouts per cycle"
setsid ros2 launch tb3_nav2_sim sim.launch.py "${LAUNCH_ARGS[@]}" > "$LOG" 2>&1 &
LAUNCH_PID=$!
echo "▸ Gazebo$([ "$RVIZ" == true ] && echo ' + RViz') launching, log: $LOG"
echo "  (2nd terminal, to show Nav2's own warnings:  tail -f $LOG | grep --line-buffered 'missed its desired rate')"

if [ $PLOT -eq 1 ]; then
  python3 "$PKG/live_rate.py" --title "$TITLE" &
  PLOT_PID=$!
fi

if [ $MANUAL -eq 1 ]; then
  echo "▸ Click '2D Goal Pose' / 'Nav2 Goal' in RViz to send goals. Ctrl-C to stop."
  wait "$LAUNCH_PID"
else
  ros2 run nav2_controller_benchmark run_benchmark --label "demo_${MODE}_batch_size${BATCH}" \
      --out "$OUT" --loops "$LOOPS"
  echo
  if grep -q "reading the GPU costmap layer directly" "$LOG"; then
    echo "✓ log confirms: GpuMPPI read the GPU costmap layer (zero copy)"
  fi
  if [ "$MODE" == gpu ] && [ "$SAMPLES" -gt 0 ] && ! grep -q "viz_samples=$SAMPLES" "$LOG"; then
    echo "! GpuMPPI did not report viz_samples: rebuild it (colcon build --packages-select gpu_mppi_controller)"
  fi
  n=$(grep -c "missed its desired rate" "$LOG")
  echo "▸ Nav2 'Control loop missed its desired rate' warnings this run: $n"
  read -r -p "Press Enter to close the sim … " _
fi
