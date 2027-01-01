---
venue: TRO
year: 2025
repo: tud-amr__mpc_planner
url: https://github.com/tud-amr/mpc_planner
commit: 3002da6
paper: "Topology-Driven Parallel Trajectory Optimization in Dynamic Environments"
languages: C++, Python
ros: ROS 1 Noetic
upstream_docker: "none here; tud-amr/mpc_planner_ws has a development container and pins commits (read, its pins used for Acados and DecompUtil, not built)"
replication_files: docker/Dockerfile, docker/patch_clock.py, docker/demo/
base_image: ros:noetic-ros-base-focal (by digest)
gpu_required: "no"
data: none (simulation)
demo: "T-MPC++ (3 runs) and LMPCC (2 runs) drive a Gazebo Jackal through the paper's corridor with 12 pedestrians; own checks of duration, collisions, loop rate and plans"
run_command: docker build -f docker/Dockerfile -t osrr/tud-amr__mpc_planner:demo . && docker run --init --rm --cpus=2 --memory=6g osrr/tud-amr__mpc_planner:demo
result: partial
result_detail: "Table II with Acados instead of Forces Pro, 25-40 runs per cell: 8 of 9 mean durations within 0.7 s; with 12 pedestrians T-MPC++ 13.95 (0.98) s, 92.5 % safe, LMPCC 15.74 (2.32) s, 75 % (paper 13.6 (1.0), 93 % and 14.0 (1.5), 90 %), U-test p = 0.0002; the safe share agrees in only 6 of 9 cells (7 needed), LMPCC is clearly worse than in the paper"
fixes: "own headless launch and world file (decomp.world is missing); DecompUtil at the pinned commit; Gazebo at 0.3 of real time for 2 cores, with the planner's wall-time limits scaled by a patch in the image; OMP_WAIT_POLICY=passive; clock messages at 200 Hz"
image_size: 4.53 GB
build_minutes: 7
work_minutes: 385
date: "2027-01-01"
---

## Summary
The released planner builds and runs with the open solver Acados. The main claim holds: with 12 pedestrians T-MPC++ is faster
and more consistent than LMPCC. Most durations agree with Table II. LMPCC collides much more often than in the paper, and so
does T-MPC with 8 pedestrians, so the rule written beforehand gives **partial**. **The paper used Forces Pro (commercial);
we did not**, so the difference cannot be assigned to the code.

## Repository
ROS 1/2 planner (Apache-2.0). Companions, all cloned at the commits in the Dockerfile: ros_tools f2ff458, guidance_planner 2c41883,
pedestrian_simulator 3f1ad53, DecompUtil b4211a1, pedsim_original 8b5d634 (GPL-3.0 licence file, "BSD" in package.xml), asr_rapidxml
16d1f87, roadmap d8fa9e7 (no licence file, "TODO" in package.xml), jackal_simulator 70f3275 (no licence file, "BSD" in package.xml).
Acados c48cf11 and t_renderer 0.0.34 are the pins of `mpc_planner_ws`.

## Steps
1. `criterion.txt` was written at 01:00, before the first run of the planner; amendments are time-stamped and did not change the label rule.
2. One solver (`configuration_tmpc`, the default) serves all methods: T-MPC++ as released, T-MPC with `use_t-mpc++: false`,
   LMPCC with `n_paths: 0` (the paper's P = 0). Corridor: `maps/straight.xml` and `random_social/N_corridor.xml`.
3. On 2 cores at real time the T-MPC++ loop took about 100 ms. All cells therefore ran at 0.3 of real time. The solver, PRM and
   run limits are wall time and were divided by 0.3 (`patch_clock.py`, launch file), so they are the same in simulated time.
4. **Discarded runs.** We first missed the 60 s run limit, which then cut runs at 18 s of simulated time. Two cells of 40 runs
   (T-MPC++ and LMPCC, 12 pedestrians) were invalid and were repeated after the fix.
5. Recorder (own node): robot, pedestrians, commands, resets. It first listened to a wrong topic for the plans, so
   the plan check uses 4 extra runs per method, which are not in the table.

## Result
Duration is the authors' log, "safe" is no collision in their checker (own recorder agrees in every run) and no wall contact (none).

| Ped. | Method | Runs | Duration, paper | Here | Safe, paper | Here (95 % interval) |
| --- | --- | --- | --- | --- | --- | --- |
| 0 | T-MPC++ | 5 | 12.9 (0.0) | 13.1 (0.2) | - | 100 |
| 4 | LMPCC | 25 | 13.1 (0.4) | 13.6 (0.9) | 98-100 | 100 (87-100) |
| 4 | T-MPC | 23 | 13.0 (0.2) | 13.1 (0.15) | 100 | 100 (86-100) |
| 4 | T-MPC++ | 24 | 13.0 (0.1) | 13.2 (0.5) | 100 | 100 (86-100) |
| 8 | LMPCC | 24 | 13.8 (1.3) | 14.2 (1.7) | 96 | **75 (55-88)** |
| 8 | T-MPC | 25 | 13.3 (0.7) | 13.9 (1.2) | 96 | **84 (65-94)** |
| 8 | T-MPC++ | 25 | 13.2 (0.6) | 13.3 (0.4) | 96 | 100 (87-100) |
| 12 | LMPCC | 40 | 14.0 (1.5) | **15.7 (2.3)** | 90 | **75 (60-86)** |
| 12 | T-MPC | 40 | 14.1 (1.3) | 14.7 (1.7) | 90 | 90 (77-96) |
| 12 | T-MPC++ | 40 | 13.6 (1.0) | 13.95 (1.0) | 93 | 92.5 (80-97) |
| 12 | T-MPC++, social-force predictions (extra) | 24 | 13.6 | 13.6 (0.4) | 98 | 100 (86-100) |

Bold: outside the tolerance. Rule: C0 (no pedestrians 12.9 +- 0.5 s) yes; C1 (durations) 8 of 9, yes; C2 (safe share) 6 of 9, **no**;
C3 (12 pedestrians, T-MPC++ below LMPCC in mean and std, p < 0.05) yes, p = 0.0002; with 8 and 4 pedestrians p = 0.31 and 0.09.
C4: collisions agree in 100 % of the runs, but the own duration is within 0.3 s in only 50-88 % of them, so **no** as written. Cause: right
after a reset the planner sends one or two short commands, where our clock started. Counted from the first lasting command
(defined afterwards), 91-100 % agree. The label is partial with or without C4.

Timing (2 throttled cores, factor 0.3, load 2-14, not comparable with the paper's 16-core i9): loop 81-110 ms for T-MPC++, 47-59 ms for
LMPCC, median guidance 6.5-12 ms (paper about 5). Up to 7 % of the T-MPC++ loops exceeded 50 ms of simulated time, yet commands kept
20 Hz. **The real-time claim (below 50 ms) was not tested.**

Plan check (12 pedestrians, about 1100 plans per method): at least 98.8 % respect speed, acceleration and turn rate. All T-MPC and T-MPC++
plans keep 0.725 m (5 % margin) to the predictions; of the accepted LMPCC plans only 93 %.
Demo: 4 min 51 s, all 16 checks pass, `[demo] RESULT: PASS`, exit 0.

## How to reproduce
```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/tud-amr__mpc_planner.git
cd tud-amr__mpc_planner
docker build -f docker/Dockerfile -t osrr/tud-amr__mpc_planner:demo .
docker run --init --rm --cpus=2 --memory=6g osrr/tud-amr__mpc_planner:demo
mkdir -m 777 out   # one cell of the table, 35 min
docker run --init --rm --cpus=2 --memory=6g -v "$PWD/out:/out" osrr/tud-amr__mpc_planner:demo /opt/demo/run_cell.sh tmpcpp 12 40 0.3 /out
docker run --rm -v "$PWD/out:/out" osrr/tud-amr__mpc_planner:demo python3 /opt/demo/analyse.py /out
```

## Limitations / notes
- Defects. (1) `jackal_world.launch:7` names `decomp.world`, which is not in jackal_simulator. (2) `planner.cpp:217` prints seconds as
  "ms" (seen: "took too long: 0.30 ms"). (3) `experiment_util.cpp:45` stores the solver's initial guess as `vehicle_plan`, not the
  plan (read). (4) `acados_solver_interface.cpp:176` declares `res_ineq` but never reads it: a result that violates the
  obstacle constraints can be accepted (read; fits the 7 % of LMPCC plans above, cause not proven).
- The released settings are not exactly Table I: goal grid 3 x 3 instead of 5 x 5, and extra terminal weights. The default launch file
  starts the open-space scene, while the goal test (`ros1_jackalsimulator.cpp:149`) is for the corridor.
- The paper's LMPCC shifts its previous solution forward; the released setting does not. This may add to the LMPCC difference (not tested).
- Starts are not the same for all methods: a pedestrian that respawns during a run advances its own seed. Starts within 0.3 m of those
  of T-MPC++: 25-90 %, depending on the cell. The U-test does not need pairs.
- Entries of duration 0 (a second reset at once, "flipped robot") were left out: 5 in the eleven cells.
- Not run: TEB, Frenet planner, Guidance-MPCC (other code or older version), 50 pedestrians, TCC-MPC, real robot.

## Reviewer note (2027-01-01)
- Durations, standard deviations, p-values and collision counts of all eleven cells were recomputed from the raw logs and the recording with separate code and agree. `decomp.world`, the "ms" print and the unused `res_ineq` were confirmed in the source.
- The run at real time with more cores (`run_cell.sh tmpcpp 12 40 1.0 /out`, `--cpus=6`) was not done; it would be needed to test the paper's 50 ms claim.

## Test of this branch (2027-01-01, second computer)
i7-11700KF (8 cores), container with `--cpus=6 --memory=16g`, no GPU, Gazebo at real time (factor 1.0), 12 pedestrians. Other jobs used part of the
computer (host load 1 to 6 at the start and end of the cells). A rule with the tolerances above was written before the first run: mean duration within
0.7 s of Table II, and the paper's safe share inside our 95 % Wilson interval. All numbers were computed from the raw logs with a separate script;
collisions agree with our own recording in every run.

**Real time.** Achieved factor at least 0.996 and commands at least 19.5 Hz in every run. Control loop of T-MPC++ (released code, 13818 loops):
median 13.5 ms, 95 % below 21.1, 99 % below 26.0, maximum 37.0. No loop of the table took more than 50 ms. The copies that also computed the residuals
had a few longer loops (up to 494 ms, at most 0.06 % above 50 ms).

| Method | Paper | Released code: runs, duration, safe | With `tcpNoDelay`: runs, duration, safe |
| --- | --- | --- | --- |
| T-MPC++ | 13.6 (1.0), 93 | 49, 14.10 (1.34), 85.7 (73.3-92.9) | 39, 13.75 (0.89), 89.7 (76-96) |
| T-MPC | 14.1 (1.3), 90 | 57, 15.02 (1.76), 82.5 (71-90) | 40, 14.40 (1.59), 87.5 (74-95) |
| LMPCC | 14.0 (1.5), 90 | 61, 15.51 (2.34), 72.1 (60-82) | 40, 15.62 (2.62), 72.5 (57-84) |

T-MPC++ below LMPCC: p = 0.00004 (released) and 0.00002. Released code: no method meets both limits. With `tcpNoDelay`: T-MPC++ and T-MPC do, LMPCC
does not. Released against `tcpNoDelay`, the safe shares do not differ significantly (Fisher p = 0.75, 0.58, 1.0).

**Late robot pose.** After 0 to 16 runs of a cell, the pose reached the planner every 43 ms instead of 10 ms, with the container below one core. This looks like
Nagle's algorithm with delayed acknowledgements (not traced in the network). After a reset the old pose (x > 25) then causes a second reset: 73 of 240
log entries had length 0 (one of them a flipped robot). We left them out, and because of them each released cell was run twice (2 x 40 entries).
With `tcpNoDelay` on `/gazebo/link_states`, `/input/state_pose` and `/input/obstacles`: 10 ms in all runs, 1 of 120 entries of length 0 (flipped robot).

**Tests to explain LMPCC** (40 entries each, copy with `tcpNoDelay`; compared with its 29 of 40):
- `shift_previous_solution_forward: true`: 17.2 (2.6) s, 18 of 40 safe (Fisher p = 0.02). The shift does not explain the difference, it makes it larger.
- `pedestrian_simulator` 41f61ad, the pin of `mpc_planner_ws`, where finished pedestrians vanish: LMPCC 28 of 40, T-MPC++ 36 of 39 safe. No difference.
- Residuals: `res_eq`, which the released check reads, was 0 in every solve, because `SQP_RTI` does not compute it by default. Computed after each solve,
  `res_ineq` is above 1e-2 in 2.6 % of the accepted LMPCC solutions and 0.06 % of the selected T-MPC++ solutions. All of them (299 and 6) have the QP
  status "iteration limit", which Acados reports as success.
- Solutions with `res_ineq` > 1e-2 refused: LMPCC 31 of 39 safe (54 of 80 without, p = 0.20), T-MPC++ 34 of 40 (35 of 39 without). No effect shown.
- In all 54 collisions of the table the solver had failed in 32 to 100 % of the last 2 s (LMPCC fails in about 6 % of all iterations).

**Discarded or extra**: one start without network (the script waited for roscore for ever; now it uses `localhost` and stops after a time limit); one LMPCC cell
whose residual patch changed the released check (repeated); short runs of 3, 9 and 2 entries. From 15:07 to 15:12 the host load was above 20. Judged only
by real-time factor, command rate and loop times, no run was affected; only the discarded cell and a short run lie in these minutes.

**Corrections to the notes above**
- Defect (1): the missing `decomp.world` does no harm. `jackal_world.launch` starts Gazebo with ground plane and robot.
- Defect (4): the cause is now known, see the residuals.
- Defect (2) was seen again ("took too long: 0.0697 ms" for 69.7 ms). Defect (3) is confirmed: for T-MPC++, 63 % of the logged `vehicle_plan` samples equal none
  of the published plans.
- With Gazebo at real time and enough cores the 50 ms claim holds with Acados.

**Demo** (`--cpus=2 --memory=6g`, factor 0.3; the first time with 6 CPUs): 1 of 3 runs here ended with PASS, 2 with `RESULT: FAIL`. T-MPC++ passed its 8 checks every time. LMPCC
collided in both runs of each failed demo, less than 95 % of its plans kept the distance to the predictions, and once the mean duration was 18.6 s (limit 18 s).
The criteria were not changed. The last two demos, and a real-time cell of 3 entries without network, were run with an image built from a fresh clone of this branch
(unchanged layers came from the build cache).
