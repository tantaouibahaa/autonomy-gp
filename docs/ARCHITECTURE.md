# autonomy-gp: how the stack works

This document walks through the self-driving stack module by module: what
each part estimates or decides, which standard method it uses, and what is
still a deliberate shortcut. The README has the results.

```
 lidar x2 (noisy) + ShapeCast ─► clustering ─► tracker (KF / UKF) ─► prediction ─┐
 wheel odometry + gyro + GNSS ─► EKF pose ─► map matching ─► A* route            │
 traffic-light camera ──────────────────────────────────────────────────────────►├─► Frenet path (lateral)
                                                                                 └─► behaviour + speed constraints (longitudinal)
                                                       pure pursuit ◄── path      PID / learned policy ◄── target speed
```

## Simulation and the world

* **Godot 4.7, Jolt physics, 60 Hz.** The ego car is a `VehicleBody3D`
  (tyres, suspension, real dynamics); NPC cars are kinematic and move along
  the lane graph.
* **Lane graph** (`traffic/traffic_network.gd`). Every lane of the road
  addon, linked across road pieces and through junctions. Each signalised
  junction gets connector lanes for the straight, left and right movements.
* **NPC drivers** (`npc_car.gd`, `traffic/driver_profile.gd`):
  * **IDM** (Treiber, Hennecke, Helbing 2000) handles car following. The
    leader is found with sphere probes along the car's own path, and the gap
    is measured, not quantised. Stop lines and roundabout entries act as
    virtual standing cars.
  * **MOBIL** (Kesting, Treiber, Helbing 2007) handles discretionary lane
    changes. A car changes only if its own gain, minus the politeness-weighted
    loss it causes the new follower, beats a threshold, and only if that
    follower would not have to brake harder than `safe_decel`. Nobody
    changes into a lane that is about to merge.
  * **Driver profiles** (calm, normal and aggressive) set the IDM and MOBIL
    parameters. Aggressive drivers keep short headways, cut in with small
    gaps and sometimes push through a red that has just turned.
* **Scenarios** (`autonomy/scenarios/`) each run in the full city with
  traffic. Every one has knobs (`params`) and fuzz ranges (`fuzz`).

## Perception (`autonomy/sensors/`)

* **Lidar.** Two planar RayCast3D fans, 48 beams over 120° at the front and
  96 beams over 360° on the roof, interleaved like a spinning unit. Each
  return has Gaussian range noise (3 cm) and bearing noise (0.08°). Some
  returns drop out (1 %), and ghost returns appear along the beams (0.2 %
  per beam per scan, class `unknown`). Returns are placed with the car's
  *estimated* pose, so localization error shows up in perception, as on a
  real car.
* **Segmentation is still ground-truth assisted.** Each return carries the
  class of the collision layer it hit (vehicle, pedestrian, obstacle,
  building), which is the output a segmentation network would give.
* **Clustering** (`clustering.gd`). Euclidean clustering on a grid hash,
  run per class. The neighbour distance grows with range, from 1.1 m up to
  2.6 m: neighbouring beams hit a car 1.6 m apart at 25 m, so a fixed radius
  broke every distant car into fragments. Vehicle clusters get an oriented
  box from **L-shape fitting** (Zhang et al. 2017, closeness criterion). The
  box is then extended to a typical car size on the side the sensor can't
  see; the centroid of the visible faces sits a metre or two off the real
  centre.
* **Tracker** (`tracker.gd`):
  * **Fragment merging.** Far objects still break up, so same-class
    detections inside one confirmed track's footprint are merged first
    (track-guided clustering).
  * **Association.** Mahalanobis gating (χ², 2 dof, 99.9 %) followed by the
    **Hungarian algorithm** (global nearest neighbour). Measurement noise
    scales with the size of what was seen, because the centre of a partial
    view of a big object jumps. Duplicate tracks are merged.
  * **Pedestrians and static objects** use a constant-velocity linear Kalman
    filter.
  * **Vehicles** start on that filter and switch to a **CTRV unscented
    Kalman filter** once they move, so a turning car's prediction curves. The
    L-shape box heading is fused as a yaw measurement; its residual is taken
    mod π, because a box can't tell front from back.
  * **Track management.** A track is tentative until 3 hits, confirmed after
    that, and dropped after 0.2 s (tentative) or 0.8 s (confirmed) without a
    detection. This is what keeps ghost returns out of the planner.
* **Perception metrics** (`scenarios/metrics.gd`). At 10 Hz, confirmed
  tracks are matched to the bodies the lidar actually hit (Hungarian, 2.5 m
  gate). The scores are CLEAR-MOT MOTA, misses, false tracks, ID switches,
  and position and velocity RMSE.
* `Perception.ground_truth_association = true` brings back the old oracle
  (one object per physics body), for A/B runs.

## Localization (`autonomy/localization/`)

* **EKF** (`pose_ekf.gd`):
  * **State:** *rear-axle* position, heading and gyro bias. The rear axle
    moves along the heading (kinematic bicycle). The car's centre slides
    sideways in tight turns, and propagating the centre made the filter
    blame the gyro and diverge in the roundabout.
  * **Prediction:** wheel odometry (1 % scale error, 5 cm/s noise) and a
    gyro (bias random walk, white noise) at 60 Hz. Standing still, a
    **zero-velocity update** holds the pose and learns the gyro bias.
  * **Correction:** GNSS fixes of the antenna at 10 Hz (25 cm noise, 1 %
    multipath outliers 6 m off), with χ² innovation gating. The lever arm
    from the axle to the antenna also makes heading observable. After a
    second of rejected fixes the gate re-opens, so a drifted filter can
    recover.
  * **Initialization:** the true pose at the start of the run (standing in
    for "known pose from the map").
* **Map matching** (`localizer.gd`) projects the estimated pose onto the
  route lanes.

## Prediction (`autonomy/planning/prediction.gd`)

Each tracked vehicle is matched to the lane graph and gets weighted
hypotheses, each a 4 s trajectory with a growing uncertainty:

* **Follow the lane**, branching at forks. Straight is the more likely
  branch, and yaw rate shifts weight towards the turn already under way.
* **Change lanes**, when the car is drifting sideways towards a neighbour
  lane. This is the cut-in cue.
* **The tracker's own CTRV / CV rollout**, with a small weight.

Pedestrians are predicted with constant velocity.

## Planning (`autonomy/planning/`)

* **Routing.** A\* over lanes, with lane changes as edges.
* **Reference path.** The route ahead, sampled every metre, with curvature
  speed limits and events (signals, yields, merges, goal).
* **Path: Frenet lattice** (`frenet_planner.gd`, after Werling et al. 2010):
  * **Candidates** are quintic lateral profiles d(s) from the car's lateral
    state to the lane centre, to nudges within the lane, or to a neighbour
    lane's centre, each over three transition lengths.
  * **Checking.** Each candidate is swept against static returns and against
    every predicted trajectory at the time the car would get there.
  * **Cost** combines blocked distance, clearance, offset, lateral jerk,
    lane change and hysteresis.
  * **Output.** The chosen profile shifts the reference path. Choosing a
    neighbour lane triggers a lane change, but only when every in-lane
    candidate is blocked by something static: never because of moving
    traffic or a person.
  * **Trajectory stitching.** The planner re-plans at 10 Hz from where the
    previous plan says the car should be. Starting from the measured offset
    let pure pursuit's corner cutting compound into 2 m errors.
  * **What it ignores.** Moving vehicles in our own lane and moving
    pedestrians are left to the speed planner. Swerving round a crossing
    pedestrian just takes them out of the corridor.
* **Speed: behaviour layer** (`behaviour.gd`):
  * **Constraints.** Each is a stop or slow-down point: speed limit and
    curves, signals (an unseen light counts as red if the car can still
    stop), roundabout yields, merge gap acceptance, the goal, things in the
    corridor, predicted entries into it, and occlusions.
  * **Choice.** The tightest constraint gives the target speed and the state
    (`CRUISE`, `FOLLOW`, `STOP_AT_LIGHT`, `YIELD`, `EMERGENCY_BRAKE`,
    `LANE_CHANGE`, `WAIT`, `ARRIVED`).
  * **Occlusion-aware speed.** Beside a parked car, barrier or other
    occluder next to the lane, on roads up to 60 km/h, the car slows to
    4.5 m/s past its leading edge, so that someone stepping out from behind
    it can still be stopped for. Past a pedestrian standing at the kerb it
    slows to 6 m/s.
  * **Stop lines** are aimed for 1 m short, leaving room for the
    localization error.
  * **Broken-down vehicles.** Behind a vehicle standing still with no
    signal, yield or merge to explain it, the car stops 6 m back to leave
    room to pull out. After 5 s the vehicle is treated as an obstacle and
    passed.
  * **Route lane changes** need room on both lanes. A change that can no
    longer be made triggers a re-plan.

## Control (`autonomy/control/`, `autonomy/autopilot.gd`)

* **Steering: pure pursuit**, δ = atan(2L sin α / L_d). The look-ahead grows
  with speed, and the result is capped by tyre grip.
* **Speed: PID on the target speed**, with anti-windup and a jerk limit
  (6 m/s³ for comfort, 40 m/s³ in emergencies). The commanded acceleration
  becomes engine force or brake through the car's measured response.

## Learning (`autonomy/learning/`, `tools/train_policy.py`)

* **What it replaces.** A learned longitudinal policy (an MLP with two tanh
  hidden layers of 64 units) takes over from the "tightest constraint + PID"
  step.
* **Observation.** The car's speed and acceleration plus the three tightest
  speed constraints: distance, end speed, allowed speed and kind.
* **Training.** Behaviour cloning from the rule-based planner, then DAgger.
  While the learned policy drives, the rules still label every state it
  visits, and those labels are added to the data.
* **Modes.** `--policy learned` drives on the network alone.
  `--policy shielded` lets the rules overrule it whenever they call for an
  emergency stop.

## Evaluation

* **Pass criteria.** A run passes if it reaches the goal in time with no
  collision, no red-light violation, at least 1 m from every pedestrian and
  within 1.5 m of its reference path.
* **Safety metrics.** Minimum time-to-collision on the planned path, time
  under 1.5 s TTC, time in RSS longitudinal violation (Shalev-Shwartz et
  al. 2017, ρ = 0.5 s) and hard-brake count. All are computed from ground
  truth.
* **Fuzzer** (`scenarios/fuzzer.gd`):
  * **Uniform search** samples every knob, plus the traffic mix and density,
    at random.
  * **Cross-entropy search** refits a Gaussian per knob to the worst quarter
    of runs each generation.
  * **Shrinking.** Failures are shrunk by resetting knobs to their defaults
    one at a time while the run still fails, then stored as regression cases
    (`scenarios/regressions.json`).
* **CI** (`.github/workflows/sim.yml`) runs the unit tests, the scenario
  suite, the regression cases and a fuzz smoke test on every push.
