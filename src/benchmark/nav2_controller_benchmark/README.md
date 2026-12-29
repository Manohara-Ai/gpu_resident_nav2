# nav2_controller_benchmark

Runs a fixed goal sequence and measures any Nav2 controller. Source the workspace and run from its root.

## CPU vs GPU
    src/benchmark/nav2_controller_benchmark/scripts/run_baseline.sh --loops 3 --time-steps 56

Results and logs go to `results/<timestamp>/`. Set `--time-steps` for a fair comparison,
as the CPU (56) and GPU (40) defaults differ. See `--help` for all options.

## Single runs and sweeps
    B=src/benchmark/nav2_controller_benchmark/scripts/run_benchmark.sh
    $B stock_mppi --loops 3
    $B mppi --sweep FollowPath.batch_size=2000,10000 --repeat 2

| Option | Meaning |
|---|---|
| `--set KEY=VALUE` | override a parameter |
| `--sweep KEY=V1,V2` | one run per value |
| `--plugin NAME` | choose the controller plugin |
| `--repeat N` | repeat each run |
| `--loops N` | repeat the goal list |
| `--goals FILE` | use other goals |
| `--out DIR` | results directory (default `results`) |

Compare saved runs:

    ros2 run nav2_controller_benchmark compare_results results

## Metrics
- **Per goal:** result, sim time, distance, recoveries
- **Period:** time between `cmd_vel_nav` messages (50 ms is on target at 20 Hz)
- **Late %:** periods over 1.5 times the target
- **CPU %:** `controller_server`, as a share of one core
