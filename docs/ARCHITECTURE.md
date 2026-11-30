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
    stop), roundabout yields, merges, the goal, things in the
    corridor, predicted entries into it, and occlusions.
  * **Acceleration: the ACC model** (Kesting, Treiber & Helbing 2010).
    * Every constraint is a leader: a car moving at its speed, or something
      standing still (a stop line, a pedestrian, the goal).
    * The Improved IDM, blended with the constant-acceleration heuristic,
      gives the acceleration behind each one; the lowest wins.
    * Slow zones (curves, lower limits, occlusions) lower the desired speed
      ahead of them instead.
    * The result is continuous in the gap. A same-speed cut-in 6 m ahead
      brakes at about 2 m/s², not 8.
    * The IIDM term is bounded by the brakes (9 m/s²): a predicted cut-in
      at zero gap otherwise produced -2366 m/s² commands.
    * This replaced "tightest target speed + PID", whose target jumped from
      frame to frame.
  * **State.** The constraint that sets the acceleration names the state
    (`CRUISE`, `FOLLOW`, `STOP_AT_LIGHT`, `YIELD`, `EMERGENCY_BRAKE`,
    `LANE_CHANGE`, `WAIT`, `ARRIVED`).
  * **Merges: virtual vehicles.**
    * Cars on the lanes we merge with are projected onto our path by their
      distance to the join point.
    * Those that get there first are leaders to follow in.
    * One beside us at our pace that won't leave a gap is let past (MOBIL's
      safe deceleration, 3 m/s²).
    * A faster car never slows us down: on an acceleration lane, slowing
      for fast traffic is how merges go wrong.
    * The last resort is waiting at the start of the taper, never inside it.
    * The final ramp stretch takes the highway's speed.
  * **Phantom braking.** A predicted crossing only counts if we would be
    there at the same time; one behind or beside us crosses after we have
    passed.
  * **Occlusion-aware speed.** Beside a parked car, barrier or other
    occluder next to the lane, on roads up to 60 km/h, the car slows to
    4.5 m/s past its leading edge, so that someone stepping out from behind
    it can still be stopped for. Past a pedestrian standing at the kerb it
    slows to 6 m/s.
  * **Stop lines** are aimed for 1 m short, leaving room for the
    localization error.
  * **Broken-down vehicles.** Behind a vehicle standing still with no
    signal, yield or merge to explain it, the car stops 8 m back to leave
    room to pull out. After 3.5 s the vehicle is treated as an obstacle and
    passed, creeping past once the pull-out has started.
  * **Route lane changes** are made at speed, like a driver reading the
    signs:
    * **Window.** Requested 70 m (town) or 160 m (highway) before they must
      happen, at the first acceptable gap.
    * **Gap acceptance** is per tracked object (MOBIL's safety criterion):
      nothing alongside, and nobody made to brake harder than 2 m/s².
    * **No gap yet.** The car signals and eases off to slot in behind the
      moving car that is in the way.
    * **Lateral move.** A minimum-jerk quintic over about 4.5 s of travel,
      with zero lateral speed and acceleration at both ends.
    * **Stopping.** The end of the lane is only a wall once the car is close
      enough to have to stop for it.
  * **Junction connectors** are quintic Hermite curves with zero curvature
    at both ends, so there is no steering step entering or leaving a turn.
    Curve speeds use 2.2 m/s² of lateral acceleration in town and 2.6 on
    the highway.
* **Supervisor** (`supervisor.gd`): a minimal-risk-manoeuvre layer over the
  planner.
  * **Drifting** off the path (over 1 m or 15°) caps the speed.
  * **MRM.** Far off it (over 4 m, or 75° of heading error), or after a
    collision, the car makes a controlled stop with hazard lights on.
  * **Recovery.** It then re-localizes, only onto lanes it faces along, and
    rejoins at walking pace.
  * **Stranded.** If no such lane is within reach, it stays parked with the
    hazards on.
  * **Why.** Before this layer, a car knocked off the highway kept chasing a
    pure-pursuit target inside its own turning circle at cruise speed, and
    circled off-road for ever. The fuzzer now fails any run with more than
    1 s off-road.

## Control (`autonomy/control/`, `autonomy/autopilot.gd`)

* **Steering: pure pursuit**, δ = atan(2L sin α / L_d).
  * The look-ahead grows with speed.
  * The result is capped by tyre grip and rate-limited for comfort (lateral
    jerk grows with v²).
  * When the usual target would sit inside the turning circle (far off the
    path), it looks further along.
* **Speed: the ACC acceleration**, jerk-limited:
  * 2.5 m/s³ normally and 1.8 pulling away;
  * the emergency path is the only one allowed more.
* **Actuation** (`ego_car.gd`):
  * The commanded acceleration becomes engine force or brake through the
    car's measured response (`tools/calibrate_ego.gd`).
  * The brake response is far from linear.
  * Drag and rolling resistance are compensated.
* **Vehicle:**
  * 1500 kg with a realistic centre of mass;
  * tyre friction about 1.05, which gives about 10.7 m/s² of peak lateral
    grip on the calibration circle (it was 4.0, about 4 g, so the car could
    never slide);
  * visible body roll and pitch.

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

## Crashes and physics in the world

* **Detection.** NPC cars drive kinematically, and two kinematic bodies
  never collide. TrafficNetwork therefore checks every car's box against
  its neighbours on the actor grid each tick (SAT).
* **On impact** the cars involved become real rigid bodies:
  * they carry their velocity, yaw rate and model mass (hatchback 1250 kg
    up to delivery van 3500 kg);
  * they slide to a stop on scrubbing tyres;
  * they stay where they end up as wrecks, with hazard lights on, that
    traffic and the ego must get round.
* **The ego** is caught 25 cm before contact. The NPC turns dynamic first,
  so the collision is resolved with real masses. An infinitely heavy
  kinematic NPC once shoved the ego to 74 m/s and off the road; that was
  the highway-merge spin.
* **Effects** are looks only, skipped headless, and use local random
  streams: sparks, debris, a lingering plume and camera shake.
* **NPC traffic:**
  * zipper merges at on-ramps (whoever reaches the join first leads);
  * a MOBIL safety check before pulling out round an obstacle;
  * leader search on the actor grid at 20 Hz instead of 12 physics probes
    per car per tick.

## Rendering and performance

* **Simulation:**
  * 60 Hz physics with physics interpolation, and at most 4 catch-up ticks
    per frame;
  * pre-sampled lane polylines;
  * direct ray queries for the lidar;
  * closed-form tracker maths instead of matrix allocations.
* **Rendering:**
  * repeated static meshes (crosswalk stripes, street lights, trees,
    buildings, signal poles) are merged into chunked MultiMeshes at load;
  * the signals share their meshes and materials;
  * pedestrians stop animating off screen and fade out beyond 120 m.
* **Graphics presets** (F2): MetalFX temporal upscaling (FSR 2 elsewhere) at
  0.5 / 0.67 / 0.85 render scale, with SSAO, SSIL and shadow cascades per
  preset.
* **Look:**
  * CC0 Poly Haven PBR materials on the asphalt (the road addon's marking
    texture becomes a worn-paint mask), the pavements and the facades;
  * shader-classified materials on the Kenney kits (glass, clear-coat car
    paint in real-world colour shares, brake lamps, rubber);
  * natural foliage.
* **Measuring:** `--bench N [--prof] [--shot f.png] [--crash-shot f.png]`.

## Evaluation

* **Pass criteria.** A run passes if it reaches the goal in time with:
  * no collision;
  * no red-light violation;
  * at least 1 m from every pedestrian;
  * within 1.5 m of its reference path;
  * no more than 1 s off the road.
* **Comfort metrics:**
  * longitudinal jerk;
  * lateral acceleration and jerk;
  * steering rate;
  * stops, unforced stops (nothing to stop for) and stops before a lane
    change;
  * the slowest speed at the start of a lane change;
  * NPC-on-NPC crashes.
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
