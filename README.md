# autonomy-gp

[![sim](https://github.com/tantaouibahaa/autonomy-gp/actions/workflows/sim.yml/badge.svg)](https://github.com/tantaouibahaa/autonomy-gp/actions/workflows/sim.yml)

autonomy-gp is a modular self-driving stack in a simulated city, built in Godot 4.7 (Jolt
physics), and tested the way AV stacks are tested: a scenario fuzzer looks for
failures, the failures are shrunk into regression cases, and CI runs everything
on every push.

The ego car is a real `VehicleBody3D`. It doesn't read the simulator's state. It
works from noisy lidar returns, wheel odometry, a gyro and GNSS:

```
 noisy lidar x2 ─► clustering + L-shape boxes ─► tracker (KF / CTRV-UKF, Hungarian) ─► lane-aware prediction ─┐
 odometry + gyro + GNSS ─► EKF pose (rear axle, ZUPT) ─► map matching ─► A* route                               │
 traffic-light camera ──────────────────────────────────────────────────────────────────────────────────────────►├─► Frenet lattice (path)
                                                                                                                 └─► behaviour + speed constraints (speed)
                                                                   pure pursuit ◄─ path        PID or learned MLP ◄─ target speed
```

Around it are 50 NPC cars, each with an IDM/MOBIL driver model and a personality
(calm, normal or aggressive: aggressive drivers cut in and run fresh reds), plus
40 pedestrians (some of them jaywalk), signalised junctions, a roundabout, road
works and a highway loop.

![The stack slowing past parked cars that could hide a pedestrian (debug view: tracked boxes, Frenet candidates, predictions)](docs/occluded_pedestrian.gif)

## Results

### Driving comfort, physics and performance (v2)

The longitudinal controller became an ACC model, and route lane changes and
merges are now done at speed. A supervisor adds minimal-risk stops. NPC crashes
are real rigid bodies, and the ego has calibrated vehicle physics (see
[`docs/ARCHITECTURE.md`](docs/ARCHITECTURE.md)). Scenario suite, 55 runs,
before and after:

| Metric | Before | After |
|---|---|---|
| Longitudinal jerk, RMS | 3.07 m/s³ | ~1.7 m/s³ |
| Hard brakes (> 4 m/s²) | 90 | 34 |
| Highway merge: time yielding or waiting | 10.2 s | 0.1 s |
| Highway merge: run time | 52.5 s | ~48 s |
| Frame rate, maximized Retina window (M4) | ~13 fps | ~47 fps (medium preset) |
| Draw calls | 2659 | ~730 |

**Safety cost.** On the 173 fuzz seeds re-run with the final code, the new
stack failed 7 times and the old one 3 times. What's left: NPCs that rear-end
the ego near merges, and a few lane deviations over 1.5 m when merging at
speed. The off-road spin from the highway merge (a kinematic NPC launching the
ego) can no longer happen: NPCs have real mass, and the supervisor stops a car
that leaves its path.

### Fuzzing: failures per 1000 randomised runs

The fuzzer samples every scenario's knobs (trigger distances, speeds, timings,
traffic density, share of aggressive drivers) and the traffic seed. It ran 30
runs per scenario with the same fuzz seed both times. "Before" is the original
stack (perfect perception and pose) against the new traffic; "now" is the full
stack, which also has to deal with sensor noise and localization error.

| Scenario | Failures per 1000 (before) | Failures per 1000 (now) | Main failure modes now |
|---|---|---|---|
| `red_light` | 0 | 0 | - |
| `jaywalker` | 33 | 67 | pedestrian_too_close 2, collision 1 |
| `road_works` | 167 | 0 | - |
| `roundabout` | 0 | 33 | did_not_finish 1, collision 1 |
| `highway_merge` | 33 | 0 | - |
| `cross_town` | 167 | 0 | - |
| `cut_in` | 0 | 0 | - |
| `lead_brake` | 0 | 0 | - |
| `red_runner` | 67 | 67 | collision 2, lane_deviation 2 |
| `occluded_ped` | 567 | 133 | pedestrian_too_close 4, collision 2, lane_deviation 1 |
| `stalled_car` | 1000 | 133 | did_not_finish 4 |
| **all** | **185** (61/330) | **39** (13/330) | |

The original 6 hand-written scenarios passed 30/30, but the same stack failed
**185 times per 1000** once the world pushed back. The current stack fails **39
times per 1000**, with noisy sensors and an estimated pose instead of ground
truth. What is left is mostly at the edge of physics:
- a pedestrian stepping out 9–10 m ahead from behind a parked car;
- a fast jaywalker 13 m ahead;
- a red-light runner timed to arrive with the car.

Each one is a shrunk regression case in
[`autonomy/scenarios/regressions.json`](autonomy/scenarios/regressions.json).

### Ablation: what each part is worth

The same 40 fuzzed cases for every row (4 for each scenario except `cross_town`, fuzz seed 2). Each row
switches one part of the stack back to its simple version with `--ablate`.

| Configuration | Failures per 1000 | Collisions | Ped. too close | Did not finish |
|---|---|---|---|---|
| full stack | 100 (4/40) | 2 | 0 | 3 |
| − occlusion & kerb caution | 125 (5/40) | 3 | 1 | 2 |
| − Frenet lattice (lane centre only) | 100 (4/40) | 1 | 0 | 4 |
| − lane-aware prediction (CV only) | 50 (2/40) | 0 | 0 | 2 |
| − tracker & sensor noise (oracle objects) | 175 (7/40) | 2 | 0 | 5 |
| − EKF (true pose) | 75 (3/40) | 1 | 0 | 3 |
| original stack (all of the above off) | 200 (8/40) | 2 | 2 | 4 |

40 cases per row is a small sample: a difference of one or two failures is
noise. Removing prediction even came out slightly *better*. What does show
clearly:
- The full stack fails half as often as the original stack.
- Without the tracker, `stalled_car` fails every time: stall detection needs
  the tracker's "standing still" time.
- Occlusion awareness is what stops collisions with pedestrians hidden behind
  parked cars.

The campaign table above (330 runs per side) is the more reliable comparison.

### Learned vs. rule-based speed planning

A 2×64 MLP replaces "tightest constraint + PID":
- **BC:** behaviour cloning from the rule planner, trained on 21.5k samples
  from 42 fuzzed runs.
- **DAgger:** one more round, with the rule planner labelling the states the
  network visited itself.
- **Shielded:** the DAgger network, overruled by the rules when they call for
  an emergency stop.

All rows use the same 40 fuzzed cases.

| Configuration | Failures per 1000 | Collisions | Ped. too close | Did not finish |
|---|---|---|---|---|
| rules (constraints + PID) | 100 (4/40) | 2 | 0 | 3 |
| learned: BC | 75 (3/40) | 0 | 1 | 2 |
| learned: DAgger | 150 (6/40) | 1 | 0 | 3 |
| learned: DAgger + shield | 150 (6/40) | 2 | 0 | 3 |

Behaviour cloning matches the rule planner on these cases (validation MAE
0.26 m/s²). One round of DAgger doesn't help here: it lowers the error on the
learned policy's own states but adds failures in `stalled_car` (it creeps
where the rules wait) and one red-light violation. The shield only catches
emergency stops, so it doesn't fix those. That's an honest negative result,
and the next step would be more DAgger rounds or RL fine-tuning against the
fuzzer.

### Scenario suite (CI)

Eleven scenarios × 5 seeds, all with the full stack:

| Scenario | Passed | Collisions | Min. pedestrian distance | Min. TTC | Max lane deviation | Mean time | Jerk (RMS) | Localization error (mean / max) | MOTA |
|---|---|---|---|---|---|---|---|---|---|
| `red_light` | 5/5 | 0 | 12.20 m | - | 0.63 m | 58.4 s | 3.7 m/s³ | 0.11 / 0.37 m | 0.51 |
| `jaywalker` | 5/5 | 0 | 2.99 m | 7.5 s | 0.56 m | 39.4 s | 3.0 m/s³ | 0.14 / 0.41 m | 0.74 |
| `road_works` | 5/5 | 0 | 2.72 m | 2.1 s | 1.10 m | 58.1 s | 3.3 m/s³ | 0.16 / 0.47 m | 0.70 |
| `roundabout` | 5/5 | 0 | 8.67 m | 4.7 s | 0.74 m | 34.2 s | 3.0 m/s³ | 0.16 / 0.46 m | 0.51 |
| `highway_merge` | 5/5 | 0 | - | 8.0 s | 0.78 m | 52.5 s | 2.8 m/s³ | 0.27 / 0.74 m | -0.32 |
| `cross_town` | 5/5 | 0 | 12.24 m | 1.3 s | 0.95 m | 170.6 s | 3.3 m/s³ | 0.16 / 0.53 m | 0.52 |
| `cut_in` | 5/5 | 0 | - | - | 1.21 m | 38.4 s | 2.9 m/s³ | 0.31 / 0.98 m | -0.06 |
| `lead_brake` | 5/5 | 0 | - | 2.8 s | 1.03 m | 37.5 s | 2.7 m/s³ | 0.31 / 0.72 m | -0.11 |
| `red_runner` | 5/5 | 0 | 12.15 m | 6.0 s | 0.88 m | 21.3 s | 3.2 m/s³ | 0.20 / 0.52 m | 0.34 |
| `occluded_ped` | 5/5 | 0 | 3.19 m | 1.4 s | 0.65 m | 65.6 s | 3.0 m/s³ | 0.14 / 0.42 m | 0.62 |
| `stalled_car` | 5/5 | 0 | 12.22 m | 1.4 s | 1.28 m | 32.6 s | 2.8 m/s³ | 0.16 / 0.42 m | 0.51 |

The metrics come from simulator ground truth, never from the stack's own beliefs:
- **Safety:** collisions, red-light violations, pedestrian clearance, lane
  deviation, minimum time-to-collision on the planned path, and time in RSS
  longitudinal violation.
- **Localization:** EKF error.
- **Perception:** CLEAR-MOT tracking quality against the bodies the lidar
  actually hit.

On the highway, MOTA is weak: sparse returns from cars at 25 m/s+ produce many
short-lived tracks. That's listed under limitations.

## What's in the stack

[`docs/ARCHITECTURE.md`](docs/ARCHITECTURE.md) covers each module and the
reasoning behind it, including the bugs the fuzzer and the ablations exposed.

| | Method | Code |
|---|---|---|
| Lidar | Planar RayCast3D fans with range and bearing noise, dropout and ghost returns, placed with the estimated pose | `autonomy/sensors/lidar.gd` |
| Clustering | Range-adaptive Euclidean clustering per class, L-shape box fitting (Zhang 2017) | `autonomy/sensors/clustering.gd` |
| Tracking | Track-guided fragment merging, Mahalanobis gating, Hungarian assignment, CV Kalman filter / CTRV unscented Kalman filter, tentative/confirmed/deleted tracks | `autonomy/sensors/tracker.gd`, `autonomy/math/` |
| Localization | EKF on the rear axle (odometry + gyro bias + GNSS with lever arm), χ² outlier gating, zero-velocity updates | `autonomy/localization/pose_ekf.gd` |
| Prediction | Lane-graph matching, multi-hypothesis (lane follow / lane change / CTRV), growing uncertainty | `autonomy/planning/prediction.gd` |
| Path planning | Frenet lattice of quintic lateral profiles (Werling 2010), swept against predictions, trajectory stitching | `autonomy/planning/frenet_planner.gd` |
| Speed / behaviour | Stop-constraint speed planner + state machine, occlusion-aware speed, stalled-vehicle handling | `autonomy/planning/behaviour.gd` |
| Control | Pure pursuit, PID with anti-windup and jerk limits | `autonomy/control/` |
| Learning | Behaviour cloning + DAgger (PyTorch), MLP inference in GDScript, optional safety shield | `autonomy/learning/`, `tools/train_policy.py` |
| NPC traffic | IDM car following, MOBIL lane changes, driver profiles, red-light runners | `npc_car.gd`, `traffic/driver_profile.gd` |
| Evaluation | Safety metrics (TTC, RSS), CLEAR-MOT, fuzzer (uniform + cross-entropy search, shrinking), regression cases | `autonomy/scenarios/` |

## Running it

Open the project in Godot 4.7 and press Play (`autonomy/sim.tscn`).

| Key | Action |
|---|---|
| `T` | Autopilot on / off (manual driving with `W A S D` / arrows, `Space` handbrake) |
| `1` - `9`, `N` | Run a scenario / the next one |
| `0` | Free drive (random destinations) |
| `R` | Race mode: time trial on the highway loop |
| `V` | Debug view: tracks, covariance ellipses, predictions, Frenet candidates |
| `L` | Lidar beams |
| `F2` | Graphics preset: low / medium / high (MetalFX upscaling) |
| `F9` | Save the last 30 s as a replay (`user://replays/`) |
| `G`, `C`, `Esc` | New destination, camera, quit |

Headless, from the project folder:

```sh
godot --headless --path . --script res://tests/run_tests.gd                      # unit tests
godot --headless --path . -- --scenarios all --seeds 1,2,3 --jobs 6              # scenario suite
godot --headless --path . -- --scenarios regressions --jobs 6                    # fuzzer findings
godot --headless --path . -- --fuzz 30 --template all --jobs 8 --shrink          # fuzz campaign
godot --headless --path . -- --fuzz 40 --template cut_in --search cem            # cross-entropy search for failures
godot --headless --path . -- --scenarios all --ablate frenet,occlusion           # ablations
godot --headless --path . -- --scenarios all --policy shielded \
      --policy-file res://autonomy/learning/policy_dagger.json                   # learned speed policy
godot --headless --path . -- --scenarios red_light --seeds 7 --params '{"green_left": 5.6}'
godot --headless --path . -- --race --laps 1                                     # time trial
godot --path . --maximized -- --bench 20 --gfx medium --prof                     # FPS + CPU per tick
```

- **Workers.** `--jobs N` runs N simulator workers in parallel, each stepping
  physics at exactly 60 Hz as fast as the CPU allows. Results go to
  `results/`.
- **Replays.** `--record-failures` (or `--record`) saves a 10 Hz replay of each
  run. Watch one with
  `godot --path . res://autonomy/replay/replay_viewer.tscn -- --replay <file>`
  (top-down; space, arrows, `+`/`-`).
- **Training data.** `--log-policy` writes (observation, expert action) pairs.
  Train with `python3 tools/train_policy.py <files> -o policy.json`.

## Scenarios

| Scenario | What it tests |
|---|---|
| `red_light` | The light turns yellow, then red, on approach. |
| `jaywalker` | A pedestrian steps off the kerb mid-block. |
| `road_works` | Cones close a lane: change lanes, then turn left. |
| `roundabout` | Yield to circulating traffic. |
| `highway_merge` | On-ramp gap acceptance into fast traffic. |
| `cross_town` | A* route through several signals and turns. |
| `cut_in` | An aggressive driver overtakes, cuts in close and brakes. |
| `lead_brake` | The lead car brakes hard to a stop at highway speed. |
| `red_runner` | A car from the side road runs its red and turns across the car's path. |
| `occluded_ped` | A pedestrian steps out from behind a parked car. |
| `stalled_car` | A broken-down car just past a blind bend: stop, then pass it. |

A run passes if it reaches the goal in time with:
- 0 collisions;
- 0 red-light violations;
- at least 1 m from every pedestrian;
- no more than 1.5 m from its reference path.

## Known limitations

- **Segmentation is ground-truth assisted.** Each lidar return carries the
  class of the collision layer it hit, standing in for a segmentation network.
  Clustering, boxes, association and velocities are all estimated. The
  traffic-light camera reads signal colours within range, field of view and
  line of sight rather than detecting them in pixels.
- **The lidar is planar** (2D fans). Far or fast cars give sparse returns, so
  highway MOTA is low, even though driving on the highway is fine.
- **NPCs drive kinematically** (IDM/MOBIL, zipper merges) and only become
  rigid bodies once they crash. They never swerve.
- **The learned policy only sets speed.** Steering is still the Frenet planner
  plus pure pursuit. There is no RL fine-tuning yet: DAgger only, since a
  rule-based expert is available on every state.
- **No MPC.** Control is pure pursuit + PID. Tracking in tight manoeuvres
  (pulling out round a stalled car) is the weakest part of control.
- **Determinism.** Results are deterministic per seed on one machine; Jolt
  isn't guaranteed bit-identical across platforms.
