---
venue: IROS
year: 2022
repo: RIVeR-Lab__tentabot
url: https://github.com/RIVeR-Lab/tentabot
commit: 6fb94da
paper: Deep Reinforcement Learning based Robot Navigation in Dynamic Environments using Occupancy Values of Motion Primitives
languages: C++, Python
ros: ROS 1 Noetic
upstream_docker: Dockerfile broken (copies tentabot-main.zip and openai_ros-main.zip, which are not in the repository)
replication_files: docker/Dockerfile.demo, docker/Dockerfile.demo.dockerignore, docker/fetch_deps.sh, docker/eigen3_target.cmake, docker/demo/
base_image: ros:noetic-perception-focal
gpu_required: "no"
data: bundled (4 final PPO policies, worlds, trajectories); Gazebo models from osrf/gazebo_models fetched in the build
demo: headless Gazebo navigation tests of the paper (maps M1-M5) with the released PPO policies, the heuristic planner and TEB, counted against Fig. 7
run_command: docker build -f docker/Dockerfile.demo -t tentabot:demo . && docker run --rm --init --cpus=2 --memory=24g tentabot:demo
result: partial
result_detail: "Fig. 7 rerun complete (5 maps, 4 released PPO policies + heuristic, 10 episodes each): mean difference to the paper 2.88 of 10 per cell (criterion 2.5), so FAIL; Tentabot policies beat their laser counterparts in the novel maps M4+M5 as in the paper (2 vs 0 and 5 vs 2 of 20), but Tentabot_1DCNN_FC is not the best in the crossing map M3 (5/10, paper 10/10; laser_1DCNN_FC 9/10), and Tentabot_FC and the heuristic fail mostly in M4 (2 and 3 of 10, paper 9 and 10)"
fixes: "own Dockerfile (upstream one needs two missing zip files); packages.ros.org instead of snapshots.ros.org; FCL 0.7.0 from source; Eigen3::Eigen target defined for FCL (upstream issue 4); Python versions taken from the authors' model files (SB3 1.4.0, PyTorch 1.9.0, Gym 0.19.0); Gazebo model meshes installed in the image; headless launch without gzclient and RViz; wait for the robot and pedestrians before the test; episode success taken from the reward because the upstream success column can hold the previous episode's value"
image_size: 6.1 GB
build_minutes: 25
work_minutes: 405
date: "2026-12-27"
---

## Summary

Tentabot gives a PPO policy the occupancy values of 105 pre-sampled trajectories instead of raw laser data. The
repository has the training logs and the four final policies of the paper, and the world with its five test maps, so
the paper's test (Fig. 7, successes out of 10 episodes) can be repeated without training.

All of it runs headless on the CPU. I ran 5 maps x 6 methods x 10 episodes (300 episodes). The pass criterion, written
before, **failed**: the mean absolute difference over the 25 scored cells is 2.88 successes of 10 (limit 2.5), and
Tentabot_1DCNN_FC is not the best method in the crossing map. The paper's claim for the two novel maps holds in
direction: each Tentabot policy has more successes in M4+M5 than its laser counterpart. The totals are lower than the
paper's for every method. Result: **partial**.

## Repository

- C++ nodes `map_utility_server` (local octomap) and `tentabot_server` (trajectory values; also the heuristic planner).
- Python PPO training and testing (`scripts/tentabot_drl`), Stable-Baselines3. The Gym environment is in a second
  repository, RIVeR-Lab/openai_ros (commit 560619d; its TurtleBot3 environment is unchanged since the commit
  "Implementation of IROS22 submission").
- `worlds/validation.world` contains M1-M5. The environment names them `validation_overtaking`, `validation_passing`,
  `validation_crossing`, `museum_static`, `museum_static_and_dynamic`.
- The settings used by the test (map, planner, pedestrians, world, robot) were last changed on 3-4 April 2022, with the
  data of the IROS submission. The TEB launch file was added in April 2023 (issue 3).
- Open issues: 3 (TEB test script), 4 (Eigen3 error with FCL). Branches `melodic` and `noetic-devel-v0` are older.

## Steps

1. **Target.** The paper (arXiv 2208.08034) has no results table; Fig. 7 has bar charts of successes in 10 episodes.
   I read them from the images in the PDF. It gives no time or path length.
2. **Criterion**, written before the first simulation: PASS if (A) the mean absolute difference over 25 cells (4
   policies and the heuristic, 5 maps) is at most 2.5 of 10; (B) in M4+M5 Tentabot_FC > laser_FC; (C) in M4+M5
   Tentabot_1DCNN_FC > laser_1DCNN_FC; (D) in M3 no scored method is above Tentabot_1DCNN_FC. TEB is an unscored extra.
3. **Upstream Dockerfile**: stops at `COPY openai_ros-main.zip`: `"/openai_ros-main.zip": not found`.
4. **Own image** (`docker/Dockerfile.demo`). Problems and fixes:
   - `ros-noetic-mav-msgs` is not in the ROS repository: `mav_msgs` built from ethz-asl/mav_comm.
   - `Target "map_utility_server" links to target "Eigen3::Eigen" but the target was not found` (upstream issue 4). The
     package's `cmake/FindEigen3.cmake` hides Eigen's own configuration file and does not define the target that FCL
     links to. `docker/eigen3_target.cmake` defines it, through `CMAKE_PROJECT_tentabot_INCLUDE`.
   - `no matching function for call to 'fcl::Convex<float>::Convex(...)'` with FCL 0.6.1: FCL 0.7.0 is needed.
   - The assembler needed more than 10 minutes for `map_utility.cpp`; `-gno-variable-location-views` (debug data only)
     reduced the workspace build from 17 to 7 minutes. The scored run used the image without this option.
   - Python versions come from `system_info.txt` inside `trained_model.zip`.
   - The meshes of the obstacles in M4 and M5 come from osrf/gazebo_models. I checked that all 83 models of the world,
     the 11 pedestrians and the robot are in the simulation, and that the scan and the depth cloud are published.
5. **Headless run.** `docker/demo/tentabot_headless.launch` starts the upstream nodes with the upstream configuration.
   The upstream test script runs unchanged through `run_policy.py`, which first waits for the simulation (the script
   allows 1 s for the first odometry message) and records the time of each step. The heuristic planner and TEB have no
   upstream test script; `planner_episodes.py` applies the environment's rules (goal within 0.25 m; failure when a
   laser range is below 0.25 m) and the planner's time limit of 180 s.
6. **Step timing.** The environment pauses 0.15 s of wall time per step, so the simulated time per step depends on the
   speed of the computer. From the rewards and lengths in the authors' `monitor.csv` files, the straight-line speed of
   successful episodes gives a lower bound of the simulated time per step: the best episodes of most training runs
   reach 0.09-0.13 s. Here the median was
   0.11-0.15 s during the scored run, so the pause was left as it is.
7. **Smoke tests** (unscored): M1 Tentabot_1DCNN_FC 1/2, M4 heuristic 1/1, M4 TEB 1/1.
8. **Scored run**, once, 4 h 15 min: FAIL.
9. **Unscored checks** after the failure, to look for a setting that explains the differences (10 episodes each):

   | Check | Map, method | Scored run | Check | Paper |
   | --- | --- | --- | --- | --- |
   | Failure only at real contact (laser range < 0.13 m) | M3 heuristic | 3 | 4 | 7 |
   | | M4 heuristic | 3 | 4 | 10 |
   | | M5 heuristic | 0 | 0 | 6 |
   | Slow motion: Gazebo at 0.4 of real time, pause 0.30 s | M4 heuristic | 3 | 0 | 10 |
   | | M4 Tentabot_FC | 2 | 2 | 9 |
   | | M3 Tentabot_1DCNN_FC | 5 | 9 | 10 |

   The failure rule does not explain the heuristic's results, and computing time does not explain M4. For
   Tentabot_1DCNN_FC in M3, slow motion gave the paper's level; with 10 episodes this can still be chance (Fisher
   exact test 5/10 against 9/10: p = 0.14).

## Result

Successes in 10 episodes, scored run (paper, Fig. 7, in brackets):

| Map | TEB (unscored) | Heuristic | laser_FC | Tentabot_FC | laser_1DCNN_FC | Tentabot_1DCNN_FC |
| --- | --- | --- | --- | --- | --- | --- |
| M1 overtaking | 8 (10) | 8 (3) | 1 (4) | 3 (3) | 7 (10) | 5 (8) |
| M2 passing | 4 (8) | 4 (0) | 5 (8) | 6 (9) | 6 (9) | 4 (3) |
| M3 crossing | 4 (6) | 3 (7) | 6 (2) | 6 (4) | 9 (8) | 5 (10) |
| M4 static | 8 (9) | 3 (10) | 0 (2) | 2 (9) | 2 (0) | 4 (2) |
| M5 static and dynamic | 0 (2) | 0 (6) | 0 (0) | 0 (1) | 0 (0) | 1 (2) |
| Sum of 50 | 24 (35) | 18 (26) | 12 (16) | 17 (26) | 24 (27) | 19 (25) |
| Mean difference per map | 2.2 | 5.2 | 2.4 | 2.6 | 1.8 | 2.4 |

```
[demo] FAIL  A mean absolute difference 2.88 <= 2.5 of 10 over 25 cells
[demo] ok    B M4+M5: Tentabot_FC 2 > laser_FC 0
[demo] ok    C M4+M5: Tentabot_1DCNN_FC 5 > laser_1DCNN_FC 2
[demo] FAIL  D M3: Tentabot_1DCNN_FC 5 is not below any other scored method
[demo] RESULT: FAIL
```

- The four policies alone differ by 2.3 of 10 per cell; the heuristic by 5.2.
- With 10 episodes on both sides, four single cells differ at p < 0.05 (Fisher exact test, no correction for the 30
  comparisons): heuristic in M4 (p = 0.003) and M5 (0.011), Tentabot_FC in M4 (0.005), Tentabot_1DCNN_FC in M3 (0.033).
- B and C have the paper's direction, but the counts are small (2 against 0 and 5 against 2 of 20).

The default command runs only 3 episodes of M1 with Tentabot_1DCNN_FC. With the final image it gave 2/3. For such a
subset the script does not compare with the paper; it prints
`RESULT: COMPLETED, episodes recorded for 1 method-map pair(s). This shows only that the software runs; it is not a comparison with the paper.`

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/RIVeR-Lab__tentabot.git
cd RIVeR-Lab__tentabot
docker build -f docker/Dockerfile.demo -t tentabot:demo .
docker run --rm --init --cpus=2 --memory=24g tentabot:demo        # 3 episodes, about 3 minutes

# the whole of Fig. 7, about 4 h 15 min
mkdir -p out && chmod 777 out
docker run --rm --init --cpus=2 --memory=24g -v "$PWD/out:/out" -e OUT_DIR=/out -e EPISODES=10 \
  -e MAPS="M1 M2 M3 M4 M5" \
  -e METHODS="Tentabot_1DCNN_FC Tentabot_FC laser_1DCNN_FC laser_FC heuristic TEB" tentabot:demo
```

A second start with the same `out` folder continues with the pairs that are not done. With the NVIDIA runtime as
default, add `-e NVIDIA_VISIBLE_DEVICES=void`. The checks of step 9 use `-e COLLISION_RANGE=0.13` and
`-e GAZEBO_RATE=400 -e STEP_SLEEP=0.30`.

## Limitations / notes

- **Success column of the upstream test script.** `tentabot_drl_testing.py` copies the goal status right after
  `env.step`, but the status arrives through a ROS topic, so the value can still be that of the previous episode. In
  the scored run the column `success` of `testing_result_log.csv` was wrong in 20 of 200 episodes, mostly for the laser
  policies (sum 66 instead of 72). I count successes from the episode reward (+8 or -5 at the end), which cannot be
  mixed up in these maps. Whether the paper's counts were made with this column is not known.
- **M4 in the combined test mode.** With `world_name: validation`, `museum_static` increases the episode counter twice
  (`turtlebot3_tentabot_drl.py`, lines 867 and 875), so by reading the code M4 would get about 6 episodes instead of 10 and
  M5 the rest. I did not run this mode; every map ran on its own here.
- Not explained: why the heuristic planner and Tentabot_FC collide so often in the static map M4. Most failures of the
  heuristic come after 7-9 m of path. Did the paper's heuristic run use other planner weights than the committed file?
- The paper does not state the failure rule for the heuristic and TEB; I used that of the learned policies.
- TEB uses the launch parameters that the authors published in 2023 after issue 3, where they tell the user to send the
  goal by hand in RViz; my script sends it instead.
- One scored run. The computer was shared (load average up to about 50 on 16 threads); rendering of the depth camera was
  by software (llvmpipe) on 2 CPUs. Results of timing-coupled simulations like this one change between runs.
- No training was run. Tentabot_2DCNN_FC, laser_image and laser_rings are not in Fig. 7 and were not tested. The
  real-robot test needs the robot.
- The package is compiled with `-march=native`: the image runs only on CPUs like that of the build computer.

## Reviewer note (2026-12-27)

- All 300 episodes counted again from the raw files with separate code: same table, same mean difference (2.88), same 20 wrong entries in the upstream success column (66 against 72).
  Fig. 7 was read again from the page image: all 30 values as in the criterion. The double count of `museum_static` was read again in the source: 6 episodes instead of 10.
- A clue that the log above does not mention: in M4, 6 of the 8 failures of Tentabot_FC have a reward of -0.5 to -1.4 and a path of 11.9 to 15.2 m (the two successes: 14.5 and 15.0 m). The robot
  had covered most of the route, so these collisions happen late, not at the first obstacles. The check with real contact (0.13 m) was run only for the heuristic. Open.

## Test of this branch

Done on 2026-12-27, after the replication, with a clean clone of this branch. All of it is unscored; the result of the
scored run above does not change.

**Where the robot fails in M4.** The pose and the laser scan were recorded in extra episodes. In every collision the
nearest laser point lies on an obstacle of the world file (within 4 cm of the axis of the leg, for the table legs).

| M4, direction of the released code, (8, 5) to (14, -5) | Successes | Where the failures are |
| --- | --- | --- |
| Heuristic | 1 of 8 | 4 at the west legs of `table_clone_1`, 2 at the west legs of `table_clone_5`, 1 at an east leg of `table_clone_2` (1.07 m before the goal) |
| Tentabot_FC (stopped by hand after 5 episodes) | 1 of 5 | 1 at the same leg of `table_clone_2` (0.96 m before the goal), 2 at the lamp post and 1 at the wall, close to the start |

- In all of them the smallest range is 0.19 to 0.25 m: the 0.25 m rule ends the episode, next to a leg of 4 cm diameter.
- The goal is not too close to an obstacle: 0.83 m to the nearest table leg, more than 0.9 m to the walls.
- Odometry and the true pose of Gazebo agree within 0.03 m.
- The planner's map contains the table legs: legs nearer than 1.5 m were occupied in 1709 of 1711 checks (Tentabot_FC)
  and 457 of 460 (heuristic).
- The Gazebo models are the same as in 2022: the last change of the seven models in osrf/gazebo_models is from 2017 or
  earlier. The tables in question are defined in the world file itself.
- The policies were trained with trajectory set `20220207_223653`, the configuration names `20220323_142544`. The
  trajectory and velocity files of both are identical.
- The recording slowed the simulation down in these two tests, so the counts should not be compared with the table above.

**Direction of M4 and M5 in Fig. 6.** The seven orange tables of panel M4 fit the world file to 0.3 pixels when the picture is
turned by 180 degrees. Then the green dot ("initial point") is at (14.1, -5.7) and the red dot (goal) at (7.8, 4.8). The
released `openai_ros` starts at (8, 5) and has its goal at (14, -5), the opposite direction. Panel M5 gives the same (0.3 pixels; green dot at (23.9, -5.6), red dot at
(17.1, 4.7); code from (17, 5) to (24, -6)). The shadows fall in the same
direction in all five panels, so all of them seem to be turned. If the dots were placed as if the picture were not turned,
the code is right and only the figure is misleading. M4 was run in the direction of the figure, with changed copies of two
files (not in this branch):

| M4 | Released direction, scored run | Direction of Fig. 6 | Paper |
| --- | --- | --- | --- |
| Heuristic | 3 of 10 | 7 of 8 | 10 of 10 |
| Tentabot_FC | 2 of 10 | 3 of 8 | 9 of 10 |

The direction could explain the heuristic's result (Fisher exact test 3/10 against 7/8: p = 0.02), but not that of
Tentabot_FC. In the Tentabot_FC test the computer was busy and the simulated time per step was 0.076 s, below the range
of 0.10 to 0.15 s, so this number is weak. M1, M2, M3 and M5 were not run in the other direction.

**Success column of the test script.** The column was compared with the environment's own message for every episode, in
16 episodes of M3 (8 laser_FC, 8 laser_1DCNN_FC). The upstream line was wrong in 6 of 16. With this change of line 294 of
`scripts/tentabot_drl/tentabot_drl_testing.py`, in a copy, all 16 were right:

```diff
-            goal_reached = gr
+            goal_reached = 1.0 if done and reward > 0 else 0.0
```

At the end of an episode the reward is +8 (goal) or -5 (failure). The branch does not contain this change.

**Changes of the scripts after the scored run**: for a subset of maps or methods, `evaluate.py` printed
`RESULT: PASS (episodes completed ...)`, which could be read as a success against the paper. It now prints
`RESULT: COMPLETED ...`. The criterion and the check of the full run are unchanged: the new script gives the same table,
the same 2.88 and `RESULT: FAIL` with the files of the scored run.

**Final test.** The image was built from a clean clone; all compiled layers came from the build cache of the same day,
so the compilation itself was not repeated. The default demo gave 2 of 3 successes in M1 (paper: 8 of 10) and
`RESULT: COMPLETED`, exit code 0. The computer was busy (load about 20 on 16 threads) and the simulated time per step was
0.076 s, below the range of the scored run.
