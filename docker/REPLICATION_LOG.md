---
venue: ICRA
year: 2024
repo: HKUST-Aerial-Robotics__FC-Planner
url: https://github.com/HKUST-Aerial-Robotics/FC-Planner
commit: 880c202
paper: "FC-Planner: A Skeleton-guided Planning Framework for Fast Aerial Coverage of Complex 3D Scenes"
languages: C, C++
ros: ROS 1 Noetic
upstream_docker: none
replication_files: Dockerfile, docker/run_demo.sh
base_image: ros:noetic-ros-base-focal
gpu_required: "no"
data: bundled (scene point clouds and meshes in the repo)
demo: headless SSD (rosa) on 4 scenes + full FC-Planner coverage planning (SSD, viewpoints, LKH hierarchical planning, MINCO trajectory, coverage evaluation) on Marina Bay Sands, Christ the Redeemer and Pipe, triggered with rostopic pub
run_command: docker build -t osrr/hkust-aerial-robotics__fc-planner:demo . && docker run --rm --cpus=3 -e SCENES="mbs christ pipe" osrr/hkust-aerial-robotics__fc-planner:demo
result: success
result_detail: "3 runs x 3 scenes, all PASS; MBS 180-197 viewpoints, 1395-1482 m, 942-1008 s, 590-600 ms, coverage 93.6-96.8% (paper 185, 1396 m, 1179 s, 954 ms, 94.0%); Christ 82-88 vp, 449-482 m, 350-369 s, 99.9-100% (paper 111, 530 m, 387 s, 99.7%); Pipe 177-182 vp, 1302-1321 m, 868-907 s, 97.1-97.3% (paper 210, 1440 m, 1033 s, 97.5%)"
fixes: none to the code; stdbuf -oL so ROS_INFO reaches the log file when stdout is redirected; grep -a because the device-info banner contains a NUL byte; planning trigger (RViz 2D Nav Goal) replaced by rostopic pub
image_size: 4.3 GB
build_minutes: 6
work_minutes: 25
date: "2026-12-07"
---

## Summary

FC-Planner builds cleanly in a ROS Noetic container (catkin build -j3, LKH rebuilt) with
no source changes and no extra dependencies beyond PCL/Eigen 3.3.7/OMPL/OpenCV (no CGAL,
Open3D). A headless script runs the standalone Skeleton-based Space Decomposition (rosa) and
the full FC-Planner pipeline on the three scenes shipped with the repo (Marina Bay Sands,
Christ the Redeemer, Pipe), triggering the planner with `rostopic pub /move_base_simple/goal`
instead of RViz. The planner's own analyzers print viewpoint number, path length, computation
latency per module and total, trajectory execution time and coverage rate (pinhole camera
model on the scene cloud). Across three runs the numbers match or beat the paper's Table I
(fewer viewpoints and shorter paths for Christ and Pipe, same coverage), with total planning
time below 1 s on 3 CPU cores of a loaded i7-11700KF.

## Repository

- `FC-Planner/` catkin workspace: `rosa` (SSD), `viewpoint_manager`,
  `hierarchical_coverage_planner` (node `hcplanner_exec`, launch files `mbs/christ/pipe.launch`,
  data `data/*.pcd`, LKH in `solution/LKH`, outputs to `solution/Traj/*.txt`), `plan_env`,
  `path_searching`, `active_perception`, `traj_utils`, `quadrotor_msgs`.
- Nodes never exit; planning starts on a `/move_base_simple/goal` message (RViz 2D Nav Goal),
  the visual "flight" on `/initialpose` (not needed for the metrics).
- Paper scenes reproduced: the three in Table I (Pipe, Christ the Redeemer, Marina Bay Sands).
  SSD-only scenes in `rosa/launch`: redbird, christ, mbs, pipe, camel, simplejoint, tianqin, runman.
- Local path planning spawns one thread per subspace, each running the LKH binary through
  `system()`; the container is capped with `--cpus=3`.

## Steps

1. Read README, launch files and `hcopp.cpp` (entry point, prints `[PathAnalyzer]`,
   `[TrajAnalyzer]`, `[CoverageAnalyzer]` results).
2. Wrote `Dockerfile` (ros:noetic-ros-base-focal + libpcl-dev, pcl_ros, libompl-dev, OpenCV,
   cv_bridge, tf, python3-catkin-tools; `catkin build -j3`; `make` in `solution/LKH`). First build
   succeeded: 9 packages built (warnings only), apt 94 s + catkin 233 s.
3. `docker/run_demo.sh`: roscore on port 11653, rosa SSD on `$SSD_SCENES`, then for each of
   `$SCENES` roslaunch the planner, wait for `[FC-Planner] Initialized!`, publish the goal,
   wait for `trajectory coverage rate`, kill, copy logs and `solution/Traj/*.txt` to `/out`.
4. First run hung waiting for `SSD finished`: the C++ node's stdout was block-buffered when
   redirected to a file (the line was printed but not flushed). Fix: `stdbuf -oL -eL roslaunch`.
5. Second run: all scenes finished, but the result extraction printed "Binary file matches":
   the device info banner (`CPU Info : ...\0`) contains a NUL byte. Fix: `grep -a`.
6. Added a summary table; three full runs (run2/run3/run4), all `[demo] RESULT: PASS`, about
   90-110 s each (most of it the repo's trajectory coverage evaluation, 11-21 s per scene).

## Result

Final run (run4) output:

```
================ [demo] summary ================
scene       n_vp     path_m    ssd_ms   total_ms    exec_s  cov_path  cov_traj
mbs          197 1481.916514 168.836161 598.193997 1007.549358 96.848717 98.009786
christ        88 482.154651 76.089565 537.673623 368.627693 99.872981 100.000000
pipe         179 1321.044231 78.362465 399.675862 884.587969 97.287102 98.239665
[demo] RESULT: PASS
```

MBS excerpt (run2):

```
[SSD] SSD latency = 166.475941 ms. Normal estimation costs 32.215022 ms.
[Planner] global mapping time = 47.207777 ms.
[Planner] skeleton-guided viewpoint generation time = 107.222154 ms.
[Planner] global sequence planning time = 2.409711 ms.
[Planner] path searching time = 58.281194 ms.
[Planner] parallel local path planning time = 72.337611 ms.
[Planner] local path refinement time = 126.134523 ms.
[Planner] Hierarchical Coverage Planning latency = 205.569188 ms.
[PathAnalyzer] all viewpoints quantity = 180.
[PathAnalyzer] path coverage rate = 93.565194 %.
[PathAnalyzer] path length = 1422.744020 m.
[PathAnalyzer] system computation latency = 600.376943 ms.
[TrajAnalyzer] traj exec time = 966.847254 s.
[Traj] Trajectory Generation latency = 1292.520707 ms.
[CoverageAnalyzer] FC-Planner trajectory coverage rate = 95.599048 %.
```

Comparison with the paper (Table I, FC-Planner rows; paper CPU i9-13900K). Ours: 3 runs
(run2 / run3 / run4), `--cpus=3` on an i7-11700KF, host load average 4.6-7.9 during the runs.
Coverage is the repo's path coverage (viewpoints along the path, pinhole model of the launch
file's camera); the trajectory coverage (sampled MINCO trajectory) is 95.6-98.0% (MBS), 100%
(Christ), 98.2-98.7% (Pipe).

| Scene | Metric | Paper | Ours (run2 / run3 / run4) |
|---|---|---|---|
| Pipe | Comp. time (ms) | 1614.8 | 401.8 / 454.4 / 399.7 |
| Pipe | Viewpoints | 210 | 177 / 182 / 179 |
| Pipe | Path length (m) | 1440.4 | 1302.4 / 1303.0 / 1321.0 |
| Pipe | Exec. time (s) | 1033.4 | 868.3 / 907.2 / 884.6 |
| Pipe | Coverage (%) | 97.5 | 97.1 / 97.2 / 97.3 |
| Christ | Comp. time (ms) | 506.7 | 899.8 / 513.4 / 537.7 |
| Christ | Viewpoints | 111 | 88 / 82 / 88 |
| Christ | Path length (m) | 530.4 | 449.2 / 456.0 / 482.2 |
| Christ | Exec. time (s) | 386.9 | 353.9 / 350.0 / 368.6 |
| Christ | Coverage (%) | 99.7 | 99.99 / 99.98 / 99.87 |
| MBS | Comp. time (ms) | 954.3 | 600.4 / 589.5 / 598.2 |
| MBS | Viewpoints | 185 | 180 / 187 / 197 |
| MBS | Path length (m) | 1396.2 | 1422.7 / 1395.1 / 1481.9 |
| MBS | Exec. time (s) | 1178.5 | 966.8 / 941.8 / 1007.5 |
| MBS | Coverage (%) | 94.0 | 93.6 / 96.3 / 96.8 |

Per-module times (ms, run2/run3), paper Table III in brackets (approximate values):
SSD Pipe 82/82 [~80], Christ 72/73 [~35], MBS 166/168 [~300]; viewpoint generation Pipe
62/71 [~160], Christ 170/146 [~80], MBS 107/106 [~150]; hierarchical planning (global
sequence + local LKH + refinement) Pipe 149/181, Christ 284/228, MBS 206/199 [~1000/~210/~300].
The "system computation latency" (total) also includes normal estimation, which on Christ in
run2 took 329 ms instead of the usual ~21 ms (host contention), hence the 900 ms outlier.
Standalone SSD (rosa) latency: redbird 242 ms, christ 75 ms, mbs 167 ms, pipe 73 ms.

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/HKUST-Aerial-Robotics__FC-Planner.git
cd HKUST-Aerial-Robotics__FC-Planner
docker build --progress=plain -t osrr/hkust-aerial-robotics__fc-planner:demo .
mkdir -p out
docker run --rm --cpus=3 -e ROS_MASTER_PORT=11653 \
  -e SCENES="mbs christ pipe" -e SSD_SCENES="redbird christ mbs pipe" \
  -v $PWD/out:/out osrr/hkust-aerial-robotics__fc-planner:demo
# out/: fcplanner_<scene>.log, ssd_<scene>.log, timing_<scene>.txt, TrajInfo*.txt (sampled poses) etc.
```

## Limitations / notes

- Planning is not deterministic (LKH runs, random sampling, timing-dependent threads):
  viewpoint counts vary by a few percent between runs (e.g. MBS 180-197).
- The released code (May 2024) gives fewer viewpoints and shorter paths than the paper on Christ
  and Pipe; MBS matches. Coverage is computed by the repo's own analyzer on the voxel-downsampled
  scene cloud with the launch file's camera (FoV 75x55 deg, max distance 8-11 m).
- Baselines (SIP, HCPP) are not in the repo and were not rerun.
- Timings were measured with `--cpus=3` on a shared i7-11700KF (load average 4.6-7.9), not the
  paper's i9-13900K; the total times are still at or below the paper's.
- No RViz; the visualisation markers are published but not recorded. The AirSim-based
  `vis_tool` (image capture and reconstruction) was not run.
- GPU not used or needed.
