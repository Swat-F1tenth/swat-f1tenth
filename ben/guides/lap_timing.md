# Lap timing on a map

`scripts/lap_times.py` finds where the car was on a slam_toolbox map at every scan, then times
laps. No ROS needed (Mac Python with numpy + matplotlib).

```bash
python3 scripts/lap_times.py tracks/Lab1130_slam/Lab1130_slam.yaml <bag> [<bag> ...] \
    --lap-len 41.1 --plot paths.png
```

Per bag it prints the fit quality, re-initialisations, rejected matches and the clean laps, and
writes `<bag>/localised_path.csv` (`t,x,y,yaw,fit_err_m`).

## How
1. Distance field from the map's walls.
2. Global start: every free spot (0.25 m grid) x 72 headings with the first scan; best fit wins.
3. Tracking: wheel speed + IMU yaw rate predict, scan matching corrects. Corrections larger than
   0.3 m / 10 deg per scan are rejected; ~2 s of bad fit triggers a new global search.
4. Laps: the track's long axis from the path (PCA); a lap is between two same-direction crossings
   of its midline.

## What counts as a clean lap
- no stop longer than 1 s (excludes hits, pinning, you restarting the algorithm),
- no localiser jump over 0.5 m,
- path length within 20% of `--lap-len` (41.1 m on the 2026-11-30 layout; set it per layout).

## Check before trusting it
- `fit` median should be under ~2 cm, re-inits near 0 for a clean run.
- Look at `--plot`: paths should sit inside the track. Straight lines across the map are moments the
  car was carried or the localiser re-found itself; laps containing them are excluded.
- A changed layout (e.g. foam blocks) changes the lap, so lap times are only comparable on the same
  layout and map.

## Per-session protocol
The lab track is rebuilt differently each session, so:
- map each layout first ([mapping.md](mapping.md)) and time every run from that session on its own map,
- set `--lap-len` from that session's slow mapping lap (the clean-lap filter uses it),
- compare algorithms within a session (gap_v3 vs gap_v4 vs human), and report results across
  sessions as relative improvements (e.g. "gap_v4 X% faster than gap_v3"), not raw lap times.
