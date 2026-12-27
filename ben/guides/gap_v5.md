# gap_v5

gap_v4 with three problems fixed that showed up on the 2026-12-03 layout. Each fix comes from
replaying gap_v4's own decisions on the recorded scans (`scripts/stuck_report.py` finds the events).

## Run it
On the car, in `~/f1tenth_ws` (after `./scripts/car_profile.sh bringup` and `./scripts/servo.sh 0.57`):
```bash
source install/setup.bash && export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
ros2 run racer_algos gap_v5 --ros-args -p odom_topic:=/odom -p v_max:=3.0     # new layout
ros2 run racer_algos gap_v5 --ros-args -p odom_topic:=/odom -p v_max:=5.5     # what ran 2026-12-03
ros2 run racer_algos gap_v5 --ros-args -p odom_topic:=/odom -p v_max:=1.0     # mapping laps
```
`max_speed` (5.0) is a hard cap on top of `v_max`; raise both to go faster.

Push a new version from the Mac: `./rr car-push` from `roboracer/`, or by hand:
```bash
rsync -az --delete --exclude __pycache__ racer_algos/ <user>@<car>:f1tenth_ws/src/racer_algos/
ssh <user>@<car> "bash -lc 'source /opt/ros/humble/setup.bash && cd ~/f1tenth_ws && colcon build --symlink-install --packages-select racer_algos'"
```

## What was wrong with v4, and the fix

| Problem (v4, `gap_155635`) | Cause | v5 fix |
|---|---|---|
| Zig-zag on straights: ~2 steering direction flips per second above 1.2 m/s | v4 steers **at** the target angle, so a 6 deg wobble in the deepest point is a 6 deg steering swing even at 3 m/s | **Pure-pursuit steering toward the gap:** aim at a point `lookahead` metres away and steer the arc through it. Lookahead grows with speed, so wobbles at speed give small corrections; a tight gap close by still gives full lock |
| Pole hairpin, once a lap: stops nose-in, reverses | The opening appears at +86 deg only beside the pole, at 1.8 m/s. Steering rate was limited to 2 rad/s at every speed, so ~0.4 s to full lock while rolling ~0.6 m straight | **Speed-dependent steering rate** (2 rad/s fast, 7 rad/s slow) and **corner_speed** 1.1 m/s, reached `turn_margin` 1.4 m before a wall |
| A right-hander: 6 reverses in a row, ~20 s lost | Entered at 1.6 m/s too wide, arc ran out, speed 0, reversed a **fixed** 0.9 s, drove the same line again | **Try other arcs before giving up** (servo turns while stopped), and **reverse until there is room** (0.5-1.8 s, ends when an arc toward the turn is clear 1.0 m, or something is close behind) |

## Result, same layout, same day
| | v4 (`gap_155635`) | v5 (`v5_155026`) |
|---|---|---|
| Reversing recoveries | 28 in 198 s | **0** in 156 s |
| Steering direction flips per s (> 1.2 m/s) | 1.95 | **0.56** |
| Time at full steering lock | 16% | **2%** |
| Mean moving speed | 1.96 m/s | **2.61 m/s** |
| Top speed | 3.04 m/s | **4.05 m/s** |

v5 ran with a higher speed cap (5.5 vs 3.0), so speed is not a like-for-like comparison; the
recoveries, zig-zag and full-lock numbers are.

## Settings (new in v5; everything else as gap_v4)
| Setting | Default | What it does |
|---|---|---|
| `lookahead_min` | 0.7 m | aim distance when slow. Raise if it cuts corners |
| `lookahead_gain` | 0.45 s | aim distance grows by this x speed |
| `lookahead_max` | 2.4 m | longest aim distance |
| `steer_rate_fast` | 2.0 rad/s | steering rate allowed at >= 2.5 m/s |
| `steer_rate_slow` | 7.0 rad/s | steering rate allowed at <= 1.0 m/s |
| `corner_speed` | 1.1 m/s | speed to reach `turn_margin` before a wall. Lower if it clips tight corners |
| `turn_margin` | 1.4 m | (v4: 1.2) |
| `v_max` | 4.0 m/s | (v4: 4.5) |
| `recover_min` / `recover_max` | 0.5 / 1.8 s | reversing time bounds |
| `recover_clear` | 1.0 m | free arc that ends reversing early |
| `rear_stop` | 0.12 m | stop reversing if something is this close to a rear corner |

## Checking a run
```bash
python3 scripts/run_summary.py <bag>      # distance, speeds, closest wall, stops
python3 scripts/stuck_report.py <bag>     # every reverse/stall with what the lidar saw, zig-zag score
```
