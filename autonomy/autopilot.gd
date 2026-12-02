class_name Autopilot
extends Node

## The self-driving stack, run once per physics frame:
##   perception -> localization -> planning (route, behaviour, lane changes)
##   -> control (pure pursuit + PID)
## The car (ego_car.gd) turns the resulting acceleration and steering into
## engine force, brake and wheel angle.

signal arrived
signal route_changed

@export var perception_path: NodePath
@export var camera_path: NodePath
@export var max_accel := 3.0
@export var max_decel := 8.0
@export var max_steer := 0.6
## Comfortable lateral acceleration in curves, m/s^2 (town, highway).
@export var lateral_accel := 2.2
@export var lateral_accel_highway := 2.6
## Comfort jerk limit (m/s^3) on the commanded acceleration; emergencies use 30.
@export var jerk_limit := 2.5
## Drive on the EKF pose (odometry + gyro + GNSS) instead of the true one.
@export var use_ekf := true
## Who sets the acceleration: "rules" (constraints + PID), "learned" (the MLP
## policy alone) or "shielded" (the policy, overruled by the rules whenever
## they call for an emergency stop).
@export var longitudinal := "rules"
## Lateral planning with the Frenet lattice (off: follow the lane centre).
@export var use_frenet := true
@export var policy_path := "res://autonomy/learning/policy_dagger.json"

var network: TrafficNetwork
var planner: RoutePlanner
var loc: Localizer
var behaviour := Behaviour.new()
var prediction: Prediction
var frenet := FrenetPlanner.new()
## Lateral offsets the Frenet planner put on the reference path this frame.
var nudge := PackedFloat32Array()
var policy := MLPPolicy.new()
## (observation, expert acceleration) pairs logged at 10 Hz when log_policy is on.
var log_policy := false
var policy_log: Array = []
var _log_timer := 0.0
## Distance driven (odometry), the Frenet planner's anchor.
var odometer := 0.0
var pursuit := PurePursuit.new()
var speed_pid := PID.new(1.4, 0.25, 0.0, 3.0)
var supervisor := Supervisor.new()
## Heading error to the path, rad (for the supervisor and the HUD).
var heading_error := 0.0
## Turn signal for the lane change about to happen or under way: "", "left", "right".
var indicator := ""
var path: RefPath
var perception: Perception
var camera: TrafficLightCamera
var ekf: PoseEKF

var goal := {} # {lane, offset}
## Output of the last step: accel (m/s^2), steer (rad).
var accel := 0.0
var steer := 0.0
var active := false
var has_arrived := false
## Seconds the car has been unable to follow its route at all.
var replans := 0

var _car: VehicleBody3D
## Seconds of travel a lane change takes (lateral move), and the shortest allowed.
const LANE_CHANGE_TIME := 4.5
const MIN_CHANGE_TIME := 2.8
## The most a car we cut in front of may have to brake, m/s^2.
const SAFE_DECEL := 2.0
## How far back (at least) and ahead along the lane graph the gap check looks, m.
const GAP_BACK := 60.0
const GAP_AHEAD := 40.0
## A change under way is abandoned when the car behind in the new lane would
## have to brake ABORT_FACTOR x SAFE_DECEL, while we are no further than
## ABORT_BEFORE of the way over (it may not have seen us yet; past that we
## are in its lane and finishing is the safer move).
const ABORT_FACTOR := 1.5
const ABORT_BEFORE := 0.4
## ...for this long in a row, judged on tracks at least ABORT_TRACK_AGE s old
## (a fresh track's velocity is still settling: one-frame ghosts "drive" at 30 m/s).
const ABORT_PERSIST := 0.3
const ABORT_TRACK_AGE := 0.5
var _off_route_time := 0.0
var _lane_change_cooldown := 0.0
var _stuck_time := 0.0
## Extra deceleration while lining up with a gap for a lane change.
var _slot_accel := INF
var _blocked_change := 0.0
var _collided := false
## Lane changes given up half way (see _check_change_under_way).
var aborted_changes := 0
var _abort_time := 0.0


func _ready() -> void:
	_car = get_parent() as VehicleBody3D
	perception = get_node(perception_path)
	camera = get_node(camera_path)
	if _car.has_signal("collided"):
		_car.collided.connect(_on_collided)


func _on_collided(body: Node) -> void:
	if body is CollisionObject3D and (body.collision_layer & (2 | 4 | 8 | 16)) != 0:
		_collided = true
		if ekf:
			ekf.inflate() # a knock moves the car in ways odometry never saw


func setup(net: TrafficNetwork) -> void:
	network = net
	ekf = PoseEKF.new(0)
	planner = RoutePlanner.new(net)
	loc = Localizer.new(net)
	behaviour.planner = planner
	prediction = Prediction.new(net)
	behaviour.prediction = prediction


## Plan a route from where the car is to (lane, offset). False if unreachable.
func set_goal(lane: RoadLane, offset: float) -> bool:
	goal = {lane = lane, offset = offset}
	has_arrived = false
	return _replan()


func clear_goal() -> void:
	goal = {}
	loc.route = []
	path = null


func _replan(strict := false) -> bool:
	if goal.is_empty():
		return false
	var here := loc.locate(est_pos(), est_fwd(), 8.0, strict)
	if here.is_empty():
		return false
	var steps := planner.plan(here.lane, here.offset, goal.lane, goal.offset)
	if steps.is_empty():
		return false
	loc.set_route(steps, goal.offset, here.offset)
	replans += 1
	route_changed.emit()
	return true


func speed() -> float:
	return _car.linear_velocity.dot(_car.global_basis.z)


## Where the car thinks it is (EKF), or the truth with use_ekf off.
func est_pos() -> Vector3:
	if use_ekf and ekf and ekf.initialized:
		return ekf.pos(_car.global_position.y)
	return _car.global_position


func est_fwd() -> Vector3:
	if use_ekf and ekf and ekf.initialized:
		return ekf.fwd()
	var f := _car.global_basis.z
	f.y = 0.0
	return f.normalized()


## Maps the true world onto the estimated one: sensors see the world from
## where the car really is, but their returns are placed with the estimate.
func _pose_correction() -> Transform3D:
	var tf := _car.global_basis.z
	tf.y = 0.0
	if tf.length() < 0.2:
		tf = -_car.global_basis.y # on its side or nose-down: use the roof
		tf.y = 0.0
	if tf.length() < 0.01:
		tf = Vector3.BACK
	var true_t := Transform3D(Basis.looking_at(-tf.normalized(), Vector3.UP), _car.global_position)
	var est_t := Transform3D(Basis.looking_at(-est_fwd(), Vector3.UP), est_pos())
	return est_t * true_t.affine_inverse()


## Run the whole stack. Perception always runs (for the HUD and debug view);
## the rest only while a route is set.
func step(delta: float) -> void:
	var t0 := Prof.begin()
	if ekf:
		ekf.sense(_car, delta)
		perception.pose_correction = _pose_correction() if use_ekf else Transform3D.IDENTITY
	Prof.end("ego.ekf", t0)
	perception.update(delta)
	if goal.is_empty() or not loc.has_route():
		accel = -3.0
		steer = 0.0
		behaviour.state = Behaviour.State.IDLE
		return
	var pos := est_pos()
	var fwd := est_fwd()
	# Wheel odometry, like everything else the stack knows about itself.
	var v := ekf.speed if use_ekf and ekf else speed()

	# Localization.
	t0 = Prof.begin()
	loc.update(pos)
	Prof.end("ego.localizer", t0)
	if loc.lane_error > 4.0:
		_off_route_time += delta
		if _off_route_time > 1.0 and supervisor.mode != Supervisor.Mode.MRM:
			_off_route_time = 0.0
			_replan(true)
	else:
		_off_route_time = 0.0

	# Planning.
	odometer += absf(v) * delta
	var ahead := clampf(v * 6.0 + 45.0, 60.0, 170.0)
	t0 = Prof.begin()
	path = RefPath.build(loc, planner, ahead, lateral_accel, 4.0, lateral_accel_highway)
	Prof.end("ego.refpath", t0)
	# Supervisor: how far off our own path are we?
	if path.pts.size() > 1:
		var i0 := clampi(int(round(-path.s[0])), 0, path.pts.size() - 1)
		heading_error = fwd.angle_to(path.dirs[i0])
	if supervisor.update(v, loc.lane_error, heading_error, _collided, delta):
		if _replan(true):
			path = RefPath.build(loc, planner, ahead, lateral_accel, 4.0, lateral_accel_highway)
		else:
			supervisor.strand()
	_collided = false
	t0 = Prof.begin()
	prediction.update(perception.objects)
	_mark_stalled(path)
	Prof.end("ego.prediction", t0)
	# Path: the Frenet lattice nudges the reference path around things.
	var can_change := planner.can_change_on(loc.lane()) and _lane_change_cooldown <= 0.0
	t0 = Prof.begin()
	if use_frenet:
		nudge = frenet.plan(path, loc, perception.objects, prediction, pos, fwd, v, odometer, delta, network, can_change)
		path.apply_offsets(nudge)
	else:
		frenet.chosen = {}
	Prof.end("ego.frenet", t0)
	# Speed: the behaviour layer along that path.
	t0 = Prof.begin()
	behaviour.decide(pos, fwd, v, path, perception.objects, camera, loc, delta)
	Prof.end("ego.behaviour", t0)
	_lane_change_cooldown -= delta
	var request := behaviour.lane_change_request
	var side: String = frenet.chosen.get("change", "")
	if request == "" and side != "" and v > 1.0:
		request = "obstacle" # the planner found a lane that gets us past
	_slot_accel = INF
	indicator = ""
	if loc.blending():
		_check_change_under_way(pos, v, delta)
		indicator = _blend_side()
	else:
		_abort_time = 0.0
	if request != "" and _lane_change_cooldown <= 0.0 and supervisor.mode != Supervisor.Mode.MRM:
		_try_lane_change(request, pos, v, side, delta)
	else:
		_blocked_change = 0.0
	# A lane change the route needs but can no longer make (we were held up
	# till the lane ran out): find another way.
	if loc.next_step().get("kind", "") == "change" and not loc.blending() \
			and network.lane_length(loc.lane()) - loc.offset < 12.0 and v < 1.0:
		_stuck_time += delta
		if _stuck_time > 3.0:
			_stuck_time = 0.0
			_replan()
	else:
		_stuck_time = 0.0

	if behaviour.state == Behaviour.State.ARRIVED and not has_arrived:
		has_arrived = true
		arrived.emit()

	# Control: pure pursuit for steering, PID on speed for acceleration.
	var rear := pos - fwd * 0.99
	var want_steer := pursuit.steer(rear, fwd, v, path, 0.0)
	# Never ask for more lateral acceleration than the tyres can give.
	if absf(v) > 3.0:
		var cap := atan(7.0 * pursuit.wheelbase / (v * v))
		want_steer = clampf(want_steer, -cap, cap)
	want_steer = clampf(want_steer, -max_steer, max_steer)
	# Comfort: limit how fast the wheel turns (lateral jerk grows with v^2).
	var rate := clampf(20.0 * pursuit.wheelbase / maxf(v * v, 1.0), 0.25, 2.0)
	if supervisor.mode != Supervisor.Mode.NOMINAL or behaviour.state == Behaviour.State.EMERGENCY_BRAKE:
		rate = 2.0
	steer = move_toward(steer, want_steer, rate * delta)

	# Speed: the ACC acceleration from the behaviour layer, plus whatever
	# the lane-change gap search and the supervisor ask for.
	var a := behaviour.accel_cmd
	if _slot_accel < a:
		a = _slot_accel
	a = minf(a, supervisor.accel_limit)
	var holding := v < 0.3 and a < 0.15
	if holding:
		a = -2.0 # hold at standstill
	a = clampf(a, -max_decel, max_accel)
	var emergency := behaviour.state == Behaviour.State.EMERGENCY_BRAKE or supervisor.braking_hard
	if longitudinal != "rules" or log_policy:
		var obs := PolicyFeatures.build(v, behaviour.cruise_speed, accel, behaviour.constraints, behaviour.comfort_decel)
		_log_timer -= delta
		if log_policy and _log_timer <= 0.0:
			_log_timer = 0.1
			policy_log.append({obs = Array(obs), expert = snappedf(a, 0.001)})
		if longitudinal != "rules":
			if not policy.loaded:
				policy.load_file(policy_path)
			if policy.loaded and not (longitudinal == "shielded" and emergency):
				a = clampf(policy.forward(obs), -max_decel, max_accel)
				emergency = a < -4.0
	var j := jerk_limit
	if emergency or a < accel - 3.0:
		j = 30.0 # brake hard now
	elif accel < 0.0 and a > accel:
		# Release the brakes smoothly, but don't sit on the hold brake.
		j = 4.0 if v > 0.5 else 12.0
	elif a > accel and v < 3.0:
		j = 1.8 # pull away gently
	accel = move_toward(accel, a, j * delta)


## Flag vehicles that have stood in our way long enough to be broken down
## (before the Frenet planner decides whether to go round them).
func _mark_stalled(p: RefPath) -> void:
	for id in perception.objects:
		var o: Dictionary = perception.objects[id]
		if o.cls != "vehicle" or o.get("still_time", 0.0) < Behaviour.STALL_TIME:
			continue
		var pr := p.project(o.pos, 0.0, p.length)
		if pr.is_empty() or pr.lateral > 2.0:
			continue
		o.stalled = behaviour._stalled(o, pr.s, p)


## Change into a neighbour lane if its gap is free (`side` first if given).
## The lateral move takes about LANE_CHANGE_TIME s of travel; with too
## little lane left it is shortened, never below MIN_CHANGE_TIME. While the
## gap is taken, the car eases off to slot in behind (see _slot_accel).
func _try_lane_change(kind: String, pos: Vector3, v: float, side: String, delta: float) -> void:
	var lane := loc.lane()
	if not planner.can_change_on(lane):
		return
	var candidates := []
	if kind == "route":
		candidates = [loc.next_step().lane]
	else:
		for n in network.neighbours(lane):
			if side == "" or (side == "left") == n.left:
				candidates.push_front(n.lane)
			else:
				candidates.append(n.lane)
	var blocker := {}
	for target: RoadLane in candidates:
		var off := target.curve.get_closest_offset(target.to_local(pos))
		var room := network.lane_length(target) - off - 6.0
		var length := maxf(v * LANE_CHANGE_TIME, 12.0 if kind == "route" else 10.0)
		if room < length:
			length = room
		if length < maxf(v * MIN_CHANGE_TIME, 9.0):
			continue
		var gap := _gap_check(target, off, v, kind != "route", _planned_accel(target, off, v),
				minf(length / maxf(v, 1.0), LANE_CHANGE_TIME))
		if not gap.ok:
			if blocker.is_empty():
				blocker = gap
			continue
		var replan := []
		if kind != "route":
			replan = planner.plan(target, off, goal.lane, goal.offset)
			if replan.is_empty():
				continue
		loc.change_lane(target, pos, length, replan)
		if Session.trace:
			print("   lane change (%s, planner side '%s', behaviour '%s', reason %s, v %.1f, length %.0f)" % [kind, side,
					behaviour.lane_change_request, behaviour.reason, v, length])
		_lane_change_cooldown = 3.0
		_blocked_change = 0.0
		route_changed.emit()
		return
	# No gap yet: signal, and after a moment line up behind the moving car
	# that is in the way (ease off; never brake hard for it). Parked and
	# broken-down cars are passed, not queued behind.
	_blocked_change += delta
	if Session.trace and not blocker.is_empty() and fmod(_blocked_change, 1.0) < delta:
		print("   no gap for lane change (%s): %s, v_o %.1f, v %.1f" % [kind, blocker.get("why", "?"), blocker.get("v", -1.0), v])
	if kind == "route" and not candidates.is_empty():
		indicator = "left" if _is_left(candidates[0]) else "right"
	if not blocker.is_empty() and blocker.has("v") and _blocked_change > 1.0 and blocker.v < v + 1.0 \
			and blocker.v > 3.0:
		# It is beside or ahead and not faster: drop in behind it.
		var v_slot: float = maxf(blocker.v - 2.0, 0.0)
		if v_slot < v:
			_slot_accel = maxf(0.6 * (v_slot - v), -1.2)


## Our own acceleration over the next few seconds in `target` at `off`:
## the braking to stop at the goal if that lies just along `target`, and with
## `now` what the speed planner asks for this frame. (Before the change,
## that is braking for the end of the lane we are leaving, which the change
## itself removes: it doesn't count then.)
func _planned_accel(target: RoadLane, off: float, v: float, now := false) -> float:
	var a := minf(behaviour.accel_cmd, 0.0) if now else 0.0
	if not goal.is_empty() and goal.lane == target and goal.offset > off:
		a = minf(a, -v * v / (2.0 * maxf(goal.offset - off - 2.0, 1.0)))
	return a


## A lane change under way that has turned unsafe while we are still mostly
## in our own lane (the car behind in the new lane closing fast, or something
## now alongside there, often because we have to brake for what is ahead):
## go back, if our own lane is clear beside us, and try again later.
func _check_change_under_way(pos: Vector3, v: float, delta: float) -> void:
	var origin := loc.change_origin()
	if origin == null or loc.blend_progress() > ABORT_BEFORE or v < 2.0:
		_abort_time = 0.0
		return
	var lane := loc.lane()
	var a := _planned_accel(lane, loc.offset, v, true)
	var rear := _gap_check(lane, loc.offset, v, false, a, LANE_CHANGE_TIME * 0.5, "rear")
	if rear.ok:
		_abort_time = 0.0
		return
	_abort_time += delta
	if _abort_time < ABORT_PERSIST:
		return
	var o_off := origin.curve.get_closest_offset(origin.to_local(pos))
	if network.lane_length(origin) - o_off < maxf(v * 2.5, 12.0) + 6.0:
		return # no room left to go back
	if not _gap_check(origin, o_off, v, false, a, LANE_CHANGE_TIME, "alongside").ok:
		return
	loc.abort_change(pos, maxf(v * 2.5, 8.0))
	_abort_time = 0.0
	aborted_changes += 1
	_lane_change_cooldown = 3.0
	route_changed.emit()
	if Session.trace:
		print("   lane change aborted (%s, v_o %.1f, v %.1f, a %.1f)" % [rear.get("why", "?"), rear.get("v", -1.0), v, a])


func _is_left(target: RoadLane) -> bool:
	for n in network.neighbours(loc.lane()):
		if n.lane == target:
			return n.left
	return false


func _blend_side() -> String:
	# During the blend the reference starts beside the target lane and fades
	# in: the offset points back to where we came from.
	var b := loc.blend_at(loc.offset)
	if b.length() < 0.05:
		return ""
	var d: Vector3 = network.sample(loc.lane(), loc.offset)[1]
	return "right" if Vector3(d.z, 0.0, -d.x).dot(b) > 0.0 else "left"


## Is `lane` clear enough around offset `off` to move into? Gap acceptance
## per tracked object near that lane (MOBIL's safety criterion): nothing
## alongside; the car ahead neither too close nor so slow we'd have to brake
## hard; the car behind not made to brake harder than SAFE_DECEL, given what
## we are about to do (`a_plan`, m/s^2: our own planned deceleration is <0)
## over the `horizon` s the change takes. "Behind" and "ahead" are measured
## along the lane graph (_gap_segments): a car still on the junction
## connector that feeds the lane is behind us in it all the same.
## `check`: "all"; "rear" (alongside and behind only: is a change under way
## still safe?); "alongside". Returns {ok} or {ok: false, v: speed of the
## object in the way, why}.
func _gap_check(lane: RoadLane, off: float, v: float, need_clear_ahead: bool, a_plan := 0.0,
		horizon := LANE_CHANGE_TIME, check := "all") -> Dictionary:
	var rear_gap := 3.0
	var rear_gap_t := 0.5
	var rear_decel := SAFE_DECEL
	if check == "rear":
		# Already moving over: only bail out when it has clearly gone wrong.
		rear_gap = 2.0
		rear_gap_t = 0.3
		rear_decel = SAFE_DECEL * ABORT_FACTOR
	var segs := _gap_segments(lane, off, maxf(GAP_BACK, 4.0 * v), GAP_AHEAD)
	var here := est_pos()
	var reach: float = maxf(GAP_BACK, 4.0 * v) + GAP_AHEAD + 10.0
	for id in perception.objects:
		var o: Dictionary = perception.objects[id]
		if o.cls == "building" or o.pos.distance_to(here) > reach:
			continue
		if check == "rear" and o.get("age", 0.0) < ABORT_TRACK_AGE:
			continue
		var speed: float = o.vel.length()
		# Where is it along that lane (or the lanes before and after it), and is it in it?
		var best_rel := INF
		var inside := false
		var v_o := 0.0
		for seg in segs:
			var l: RoadLane = seg.lane
			var len := network.lane_length(l)
			# Cheap reject on the centre first.
			var co := l.curve.get_closest_offset(l.to_local(o.pos))
			var cq := network.point_at(l, co)
			if Vector2(cq.x - o.pos.x, cq.z - o.pos.z).length() > 4.5:
				continue
			var dir: Vector3 = network.sample(l, clampf(co, 0.0, len))[1]
			# On the lanes around ours, only traffic going that way: a car
			# crossing the junction is near the connector, not on it.
			if l != lane and o.cls == "vehicle" and speed > 1.0 and o.vel.dot(dir) < 0.5 * speed:
				continue
			for p in o.points:
				var po := l.curve.get_closest_offset(l.to_local(p))
				var q := network.point_at(l, po)
				if Vector2(q.x - p.x, q.z - p.z).length() > 1.9 or po <= 0.0 or po >= len:
					continue
				inside = true
				var rel: float = seg.base + po - off
				if absf(rel) < absf(best_rel):
					best_rel = rel
					v_o = maxf(o.vel.dot(dir), 0.0) if o.cls == "vehicle" else 0.0
		if not inside:
			continue
		var half_o: float = maxf(o.get("length", 4.0), 1.0) / 2.0 if o.cls == "vehicle" else 0.5
		if absf(best_rel) <= half_o + 2.0 + 1.5:
			return {ok = false, v = v_o, why = "alongside"}
		if check == "alongside":
			continue
		if best_rel > 0.0:
			if check == "rear":
				continue
			var gap := best_rel - half_o - 2.0
			var need := 4.0 + 0.6 * v + (35.0 if need_clear_ahead else 0.0)
			if gap < need:
				return {ok = false, v = v_o, why = "ahead too close"}
			if v > v_o and (v - v_o) * (v - v_o) / (2.0 * maxf(gap - 3.0, 0.5)) > SAFE_DECEL:
				return {ok = false, v = v_o, why = "ahead too slow"}
		else:
			var gap := -best_rel - half_o - 2.0
			if gap < rear_gap + rear_gap_t * v_o:
				return {ok = false, v = v_o, why = "behind too close"}
			if follower_decel(v, a_plan, v_o, gap - 3.0, horizon) > rear_decel:
				return {ok = false, v = v_o, why = "behind too fast"}
	return {ok = true}


## Deceleration a follower at `v_f`, `gap` m behind us, needs to stay behind
## while we drive on at `v` with acceleration `a` (only braking counts) for
## `horizon` s: it has to be down to our speed by the time it reaches where
## we are then. Assumes it starts braking now (it can see us), so the gap
## thresholds above leave it time to react.
static func follower_decel(v: float, a: float, v_f: float, gap: float, horizon: float) -> float:
	var b := maxf(-a, 0.0)
	var t := horizon if b < 1e-3 else minf(horizon, v / b)
	var v_end := maxf(v - b * t, 0.0)
	var d_lead := (v + v_end) * 0.5 * t
	if v_f <= v_end:
		return 0.0
	# Closing at constant speeds over the whole horizon is the other bound
	# (the old MOBIL test): whichever needs more.
	var room := maxf(gap, 0.5)
	var hold := (v_f - v) * (v_f - v) / (2.0 * room) if v_f > v else 0.0
	return maxf(hold, (v_f * v_f - v_end * v_end) / (2.0 * maxf(room + d_lead, 0.5)))


## The stretch of road a lane change into `lane` at `off` must be clear on:
## the lane itself, the lanes feeding it (junction connectors, the road
## before, an on-ramp) up to `back` m behind us, and the lanes it runs on into
## (straight on) up to `ahead` m ahead. [{lane, base}]: a point `po` m along
## `lane` is base + po - off m ahead of us (negative: behind).
func _gap_segments(lane: RoadLane, off: float, back: float, ahead: float) -> Array:
	var out := [{lane = lane, base = 0.0}]
	var seen := {lane: true}
	var frontier := [out[0]]
	while not frontier.is_empty():
		var f: Dictionary = frontier.pop_back()
		for pl: RoadLane in planner.predecessors(f.lane):
			if pl in seen:
				continue
			var entry := 0.0
			for sc in network.successors(pl):
				if sc.lane == f.lane:
					entry = sc.offset
			var seg := {lane = pl, base = f.base + entry - network.lane_length(pl)}
			if seg.base + network.lane_length(pl) - off < -back:
				continue # ends before the stretch we care about
			seen[pl] = true
			out.append(seg)
			if seg.base - off > -back:
				frontier.append(seg)
	frontier = [out[0]]
	while not frontier.is_empty():
		var f: Dictionary = frontier.pop_back()
		for sc in network.successors(f.lane):
			var nl: RoadLane = sc.lane
			if nl in seen or nl.get_meta("turn", "straight") != "straight":
				continue
			var seg := {lane = nl, base = f.base + network.lane_length(f.lane) - sc.offset}
			if seg.base + sc.offset - off > ahead:
				continue
			seen[nl] = true
			out.append(seg)
			if seg.base + network.lane_length(nl) - off < ahead:
				frontier.append(seg)
	return out
