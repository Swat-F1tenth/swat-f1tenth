# Maps

Built offline with slam_toolbox from bags recorded on the car (`../scripts/slam/run_slam.sh`).
Format: nav2 / f1tenth_gym occupancy grid (`.pgm` + `.yaml`, 0.05 m per cell). `preview.png` is
a 2x upscale for viewing.

| Map | Source | Notes |
|---|---|---|
| `Lab1130_slam` | Hand-driven lap, both directions, 0.5 m/s (2026-11-30) | Main map. ~20 m long track with a pillar at one end. |
| `Lab1130_track` | Lab1130_slam, cleaned for the sim | Only free space within 1.6 m of where the car drove; lidar rays through doorways removed (thin slivers opened away, largest region kept). Walls = everything else. |
| `Lab1203` | gap_v5 at 1.0 m/s, one lap each direction (2026-12-03) | ~25 m hallway loop: pole at one end, island hairpin at the other. |
| `Lab1203_track` | Lab1203, cleaned for the sim | Same cleaning as Lab1130_track (free space within 1.6 m of every driven path, 0.15 m opening, largest region). |
| `Lab1130_slow` | Slow gap_v3 laps, 1.0 m/s (2026-11-30) | Independent second map, same shape (rotated): confirms the first. |

For the sim use `Lab1203_track` or `Lab1130_track`. In the raw maps the white rays are lidar beams through doorways and glass. Close those
gaps so a simulated car cannot leave the track.
