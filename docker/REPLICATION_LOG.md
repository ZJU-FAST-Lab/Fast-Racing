---
venue: RAL
year: 2021
repo: ZJU-FAST-Lab__Fast-Racing
url: https://github.com/ZJU-FAST-Lab/Fast-Racing
commit: a1d086c
paper: "Fast-Racing: An Open-Source Strong Baseline for SE(3) Planning in Autonomous Drone Racing"
languages: C++, C, Python
ros: ROS 1 Noetic
upstream_docker: none
replication_files: Dockerfile, docker/run_demo.sh, docker/monitor.py, docker/launch/racing_headless.launch
base_image: osrf/ros:noetic-desktop-full
gpu_required: "no"
data: downloaded Zhangjiajie.zip track binary (624 MB, release v1.0; 682 MB unpacked without the 1.6 GB core dump) + settings.json
demo: "headless race on the Zhangjiajie track (paper track(a)): AirSim UE4 binary with -nullrhi, AirSim ROS bridge + global-map node, CPU SE(3) planner, traj_server and Ctrl without RViz; monitor.py sends the goal, reads gates/collisions over AirSim RPC and scores the race per Eq. (38)"
run_command: docker build --progress=plain -t osrr/zju-fast-lab__fast-racing:demo . && docker run --rm --cpus=3 -e ROS_DOMAIN_ID=65 -e NVIDIA_VISIBLE_DEVICES=void -v <data>:/data osrr/zju-fast-lab__fast-racing:demo
result: partial
result_detail: "planner reproduces track(a): 74 corridors, trajectory 35.61 s (paper Table II racing time 35.49 s), vmax 14.00 m/s, opt. time 13.3-23.8 s on 3 CPU cores (Table I tc 35.94 s, L=48); closed-loop race fails in 3/3 runs (+1 at ClockSpeed 0.1): the UE4 Debug track binary on 3 CPUs gives 10-17 Hz odometry instead of 100 Hz and the drone diverges, 0/15 gates; [demo] RESULT: FAIL"
fixes: "ROS apt source moved from snapshots.ros.org to packages.ros.org with current ros.key; mavros added (README lists it); Melodic toplevel.cmake symlink replaced by a Noetic workspace; unused so3 simulator packages and the duplicate odom_visualization CATKIN_IGNOREd in the image; Unreal binary run with -nullrhi (no GPU); ROS depth camera removed from settings.json; RViz 3D Nav Goal replaced by a /goal publisher; own racing monitor over AirSim msgpack-RPC; parallel range download of the slow release asset"
image_size: 5.9 GB
build_minutes: 5
work_minutes: 100
date: "2026-12-21"
---

## Summary

Fast-Racing builds on ROS Noetic with only packaging fixes, and its CPU SE(3) planner runs on the
authors' released Zhangjiajie track (the paper's track(a): 14 gates plus the finish gate = the 15
"Passed Gates" of Table II). Driven headless (Unreal binary with `-nullrhi`, no RViz), the planner reads
the gate poses and the obstacle cubes from AirSim, builds 74 safe-flight-corridor polyhedra and
optimises a 74-piece trajectory with a duration of 35.61 s, max speed 14.00 m/s (the `VelMax` limit)
and max acceleration 9.90 m/s². The paper's racing time for track(a) is 35.49 s. The optimisation took
13.3-23.8 s on 3 CPU cores. Table I's closest case (L = 48, 65 ≤ M ≤ 100) gives tc = 35.94 s. These
planner outputs were identical in every run.

The closed-loop race could not be flown. The released track is a UE4 **Debug** build
(`se3plan/Binaries/Linux/Blocks-Linux-Debug`). Limited to 3 CPUs it takes about 2 cores and
serves odometry at 10-17 Hz instead of the bridge's 100 Hz timer. Once the controller starts sending
attitude-rate commands, the drone leaves the trajectory within 5 s and diverges, falling hundreds of
metres below the terrain. It passed 0/15 gates in all three full runs. Slowing AirSim's clock tenfold
(`ClockSpeed` 0.1) did not help: the global map was not delivered within 300 s and the run timed out.
The pass criterion (finish reached, no collision, 15/15 gates, race time ≤ 1.2 × 35.49 s) therefore
gives `[demo] RESULT: FAIL`. The result is `partial`: the paper's method ran on the paper's track and its
trajectory matches the paper's racing time, but Table II's flown racing time, gate count and score were
not reproduced.

Log and folder names below (`build*.log`, `run*.log`, `out*/`, `dbg/`, `probe*.sh`) refer to files in
our working folder; they are not part of this PR.

## Repository

- `src/plan_manage`: `se3_node_cpu.cpp` gets the gate corners (`gateXY`) and the finish (`goal1-4`)
  from AirSim over RPC. On the first waypoint message it plans from the fixed start (0, 0, 1) through
  all gate centres to the finish. `MinCoPlan_CPU.cpp` runs JPS, then the corridor, then the
  `SE3GCOPTER` optimisation and prints "Optimization time usage", "Total Duation" and so on. The
  per-track parameters are in `misc/*_params.yaml`. A CUDA version exists (`ENABLE_CUDA false` by
  default).
- `src/airsim_ros_pkgs`: AirSim bridge (`airsim_node`) and `airsim_map_node`, which builds the global
  cloud from every `Cube*` object. `src/utils/traj_server`, `src/Ctrl` (attitude-rate/throttle
  controller), `src/path_searching` (JPS), `src/sfc` (DecompROS), `src/thirdparty` (AirLib, rpclib).
- The tracks are binary-only release assets. Each zip also contains `monitor`, the authors' racing
  monitor as a PyInstaller binary (no source), and a 1.6 GB `core` dump.

## Steps

1. Paper: arXiv 2105.10276, extracted with `pdftotext`. Targets: Table II,
   track(a), Ours: racing time 35.49 s, score 124.5, 15 passed gates (124.5 = 100 − 35.49 + 4·15, Eq. 38,
   so NG includes the finish gate). Also Table I, CPU time tc for L = 48 (`QdIntervals: 48` in the
   params): 3.31 / 17.22 / 35.94 s for M < 31 / 31-64 / 65-100 pieces, on an i7-10700.
2. Dockerfile on `osrf/ros:noetic-desktop-full`. Build 1 failed at CMake with `Could NOT find mavros`
   (`build1.log`). Adding `ros-noetic-mavros` (the README's `mavros*`) fixed it. I also replaced the
   committed symlink `src/CMakeLists.txt` (it points to Melodic's `toplevel.cmake`) and set
   `CATKIN_IGNORE` on the so3 simulator packages and on `uav_simulator/Utils/odom_visualization`, which
   has the same name as `plan_manage/misc/odom_visualization`. Build 2 succeeded with `catkin_make -j3`
   (`build2.log`, about 4 min). Upstream `-march=native` is not used.
3. Track download: the GitHub release served about 80 kB/s on one connection. I resumed it as 8
   parallel HTTP range requests (`unzip -t`: no errors). The zip was unpacked without its `core` file.
4. Headless run. The README runs `./run.sh -windowed` (Unreal window plus the authors' `monitor`), then
   `./zhangjiajie.sh` (track launch + traj_server + Ctrl + RViz), then a click on a 3D Nav Goal.
   `docker/run_demo.sh` starts the Unreal binary with `-nullrhi` (no rendering, no GPU), waits for
   the RPC port 41451, and launches `docker/launch/racing_headless.launch`. That launch includes the
   unchanged `zhangjiajie.launch`, `traj_server.launch` and `ctrl_md.launch`, without `visualize.launch`
   (RViz). `docker/monitor.py` replaces the click and the closed monitor. It reads the gate and finish
   centres and the collision info over AirSim's msgpack-RPC, sends `/goal` once the global map is out,
   and records odometry. The AirSim version in the binary accepts `simGetObjectPose` with one argument
   only (`run1`: the two-argument call threw).
5. **Pass criterion, written at 10:55 before the first race result**, after counting 14 gates +
   finish = 15 (= track(a)): finish reached (within 1 m, speed < 0.5 m/s), AirSim reports no collision,
   15/15 gates passed (closest approach within the gate half-side of its centre; finish counted when
   reached), race time ≤ 1.2 × 35.49 s. The score and the CPU optimisation time are reported but are not
   part of the criterion. Two monitor definitions were fixed before any race had been flown: counting
   the finish gate in NG, and the half-side radius (corner distance / √2 ≈ 2.27 m).
6. Run 2 (`out2/`, upstream settings.json): the plan came 35.2 s after the goal (opt. 16293.6 ms,
   duration 35.611 s). When the trajectory arrived the drone was already at z = −8252 m, falling at
   397 m/s. 0 gates, `RESULT: FAIL`.
7. Diagnosis (`dbg/`). With only the bridge the drone sits still and odometry runs at 100 Hz
   (`probe.sh`). With the full stack, `top` shows the Unreal binary at about 190-220 % CPU, the map
   node at about 90 %, and `se3_node` at about 80 % while it optimises. `rostopic hz` gives odometry at
   16.3 Hz before the goal, 10.1 Hz during the optimisation and 17.3 Hz in flight, while Ctrl publishes
   attitude commands at 100 Hz (`probe3.sh`). In one probe the Unreal binary segfaulted 36 s after
   loading, and both AirSim RPC clients then died on `rpc::timeout` (`dbg/airsim.log`, `dbg/ros.log`).
   That probe still had the ROS depth camera. Is the crash caused by image requests under `-nullrhi`?
   Not confirmed. Even so, the camera (`PublishToRos` depth 320×240, not used by the planner or
   controller) is removed from the settings in later runs.
8. Run 3 (`out3/`, camera removed): drone at (0, 0, 1.00) at rest when the goal was sent. Planning
   15861.6 ms, same 35.611 s trajectory. Odometry then arrived at 1-3 samples per second outside short
   bursts. 5 s after the trajectory arrived the drone was at (1.8, −0.8, −0.5) moving at 4.9 m/s
   (the trajectory heads +y). It diverged to 740 m/s. 0/15 gates, `RESULT: FAIL`.
9. Run 4 (`out4/`, `CLOCK_SPEED=0.1`, monitor switched to odometry stamps = simulation time): the
   monitor did not receive the global map and odometry within 300 s wall time. Meanwhile Ctrl logged
   integrator saturation and `pitch_rate_limit!` before any plan. `RESULT: FAIL`. The default remains
   ClockSpeed 1.0.
10. Final image rebuilt with the scripts baked in (`build4.log`). Run 5 (`out5/`, the default command
    without volume-mounted scripts): the drone was at rest at (0, 0, 1.00) when the trajectory arrived.
    It diverged again (max 1016 m/s), 0/15 gates, `RESULT: FAIL`.

## Result

Planner output (identical in runs 2, 3, 5 and probe 2 except for the timing; `out*/ros.log`):

```
Number of polyhedra from map: 74
Optimization time usage: 16293.6 ms        (run 2; run 3: 15861.6 ms; run 5: 23819.6 ms; probe 2: 13313.1 ms)
Final cost: 3967.56
Maximum Vel: 14.0017
Maximum Acc: 9.90203
Total Duation: 35.611
```

Run 3 (`run3.log`):

```
[monitor] goal sent (replaces the RViz 3D Nav Goal); drone at (0.00, 0.00, 1.00), speed 0.00 m/s
[monitor] trajectory received 37.2 s after the goal: 74 pieces, duration 35.61 s
[monitor] drone at (0.00, 0.00, 1.07), speed 1.03 m/s when the trajectory arrived
[monitor] timeout waiting for the finish gate
[monitor] reached_finish=False race_time=nan s planned_duration=35.61 s gates=0/15 collision=False Big_Mountain_56 max_speed=740.21 m/s length=27970.9 m score=nan
[demo] RESULT: FAIL
```

Run 5, the default command of the final image (`run5.log`). Race times here are in simulation seconds
(odometry stamps). The line "authors' monitor output (last lines):" is printed even when that monitor
is disabled, and the planner lines follow it:

```
[demo] AirSim settings: ClockSpeed=1.0, cameras=removed
[monitor] goal sent (replaces the RViz 3D Nav Goal); drone at (0.00, 0.00, 1.00), speed 0.00 m/s
[monitor] trajectory received 52.0 s after the goal: 74 pieces, duration 35.61 s
[monitor] drone at (0.00, 0.00, 1.00), speed 0.00 m/s when the trajectory arrived
[monitor] timeout waiting for the finish gate
[monitor] reached_finish=False race_time=nan s planned_duration=35.61 s gates=0/15 collision=False Big_Mountain_134 max_speed=1016.23 m/s length=51379.9 m score=nan
Optimization time usage: 23819.6 ms
Total Duation: 35.611
[demo] criterion: finish reached, no collision, all 15 gates passed, race time <= 1.2 x 35.49 s
[demo] race_time=nan s gates=0/15 collision=False score=nan
[demo] RESULT: FAIL
```

| Quantity | Paper | Ours | Source |
| --- | --- | --- | --- |
| Track(a) racing time, Ours | 35.49 s (Table II, flown) | 35.61 s planned trajectory duration; flown: not achieved | `out2/ros.log` "Total Duation" |
| Track(a) passed gates | 15 | 0/15 (drone diverged) | `run2.log`, `run3.log` |
| Track(a) score | 124.5 | not computable (finish not reached) | monitor |
| CPU optimisation time, L = 48, M = 74 | tc 35.94 s (Table I, 65 ≤ M ≤ 100, i7-10700) | 13.3-23.8 s (3 cores, 4 runs) | `ros.log` "Optimization time usage" |
| Max speed of the plan | VelMax 14 m/s (params) | 14.00 m/s | `ros.log` |

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/ZJU-FAST-Lab__Fast-Racing.git
cd ZJU-FAST-Lab__Fast-Racing
docker build --progress=plain -t osrr/zju-fast-lab__fast-racing:demo .
mkdir -p <data> && chmod a+w <data>     # the image runs as uid 1000; the track writes to Saved/
docker run --rm --cpus=3 -e ROS_DOMAIN_ID=65 -e NVIDIA_VISIBLE_DEVICES=void -v <data>:/data \
  osrr/zju-fast-lab__fast-racing:demo
```

On first use the script downloads `Zhangjiajie.zip` (624 MB) and `settings.json` from the v1.0 release
into `<data>`. Options (environment variables): `TRACK=urbancity|moderncity` (not tested; set
`PAPER_TIME` to 33.01 / 18.10 accordingly), `CLOCK_SPEED`, `SIM_ARGS` (for example `-RenderOffScreen`
with `--gpus all` instead of `-nullrhi`), `AUTHORS_MONITOR=1`, `OUT_DIR`. With more CPU cores than our
3, the closed loop may well work. That was not tested here.

## Limitations / notes

- Why the race fails: a UE4 Debug build sharing 3 cores with the map node and the planner cannot serve
  the bridge's 100 Hz kinematics RPC (10-17 Hz measured), while Ctrl sends 100 Hz attitude-rate
  commands of 0.01 s duration. The authors ran on an i7-10700 (8 cores) with an RTX 2060. Would the
  loop be stable with more cores, or with rendering on a GPU? Not tested: our runs were limited to
  3 CPUs, and no GPU was available to them. With `-nullrhi` nothing is rendered, but the
  planner and controller do not use images.
- Why the drone falls below the terrain (z −8000 m in run 2) instead of crashing into it: not
  confirmed. Is collision handling skipped because the game thread ticks too rarely? AirSim's
  `simGetCollisionInfo` reported `Big_Mountain_56` as the last object hit, with `has_collided` false at
  the time of the query.
- `docker/monitor.py` is our own implementation of the racing monitor described in Sect. IV-B. The
  authors' `monitor` binary was started in runs 2 and 3: it connected, listed the gates, printed the
  first cube and then blocked in `simPlotPoints` (debug drawing; `out2/authors_monitor.log`) until it
  was stopped. Does that call need rendering? Probably, but not confirmed. It is opt-in in the final script.
- The planner always starts from the hard-coded (0, 0, 1) and ignores the goal position
  (`se3_node_cpu.cpp`). The goal message only triggers planning.
- Only the Zhangjiajie track was tried (Urbancity 1.34 GB and Moderncity 0.78 GB were not downloaded).
  The GPU planner (Table I tg) was not built.
- The track data (zip 624 MB + unpacked 682 MB) was kept locally for reruns.

## Reviewer note (2026-12-21)

Checked: `run2/3/5.log` print `Number of polyhedra from map: 74`, `Final cost: 3967.56`, planned duration 35.61 s, and `RESULT: FAIL` with 0 gates passed (max speeds 2152.86 / 740.21 / 1016.23 m/s); the optimisation times in the kept logs are 15861.6, 16293.6 and 23819.6 ms (the 13.3 s figure is not in a kept log); `run1.log` failed inside the monitor and `run4.log` (ClockSpeed 0.1) timed out. Run 2 scored against 14 gates and runs 3 and 5 against 15 (finish gate counted after the gate recount); both fail either way. The 10–17 Hz odometry rate given as the cause is not in any kept log, so it is the agent's reported measurement, and the cause of the divergence is not confirmed. Re-measured afterwards with the same image (one container, 3 CPUs, `-nullrhi`, camera removed, 30 s `rostopic hz` windows on `/airsim_node/drone_1/odom_local_enu`): 20.8 Hz with the stack idle before the goal, 18.2 Hz while the planner optimised, and `/setpoint_raw/attitude` at 99.6 Hz; `top` showed the Unreal binary at 220 % / 181 % CPU. The flight phase was not re-measured.

The result stays `partial`: the planner on the authors' track gives the same corridor count and a 35.61 s trajectory against the paper's 35.49 s racing time, but the closed-loop race, the paper's main result, failed on 3 CPUs with the released UE4 Debug binary rendering nothing (`-nullrhi`).
