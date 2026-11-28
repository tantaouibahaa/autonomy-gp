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
@export var max_accel := 2.5
@export var max_decel := 8.0
@export var max_steer := 0.6
@export var lateral_accel := 3.0
## Comfort jerk limit (m/s^3) on the commanded acceleration; emergencies use 40.
@export var jerk_limit := 6.0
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
var _off_route_time := 0.0
var _lane_change_cooldown := 0.0
var _stuck_time := 0.0


func _ready() -> void:
	_car = get_parent() as VehicleBody3D
	perception = get_node(perception_path)
	camera = get_node(camera_path)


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


func _replan() -> bool:
	if goal.is_empty():
		return false
	var here := loc.locate(est_pos(), est_fwd())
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
	var true_t := Transform3D(Basis.looking_at(-tf.normalized(), Vector3.UP), _car.global_position)
	var est_t := Transform3D(Basis.looking_at(-est_fwd(), Vector3.UP), est_pos())
	return est_t * true_t.affine_inverse()


## Run the whole stack. Perception always runs (for the HUD and debug view);
## the rest only while a route is set.
func step(delta: float) -> void:
	if ekf:
		ekf.sense(_car, delta)
		perception.pose_correction = _pose_correction() if use_ekf else Transform3D.IDENTITY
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
	loc.update(pos)
	if loc.lane_error > 4.0:
		_off_route_time += delta
		if _off_route_time > 1.0:
			_off_route_time = 0.0
			_replan()
	else:
		_off_route_time = 0.0

	# Planning.
	odometer += absf(v) * delta
	var ahead := clampf(v * 6.0 + 45.0, 60.0, 170.0)
	path = RefPath.build(loc, planner, ahead, lateral_accel)
	prediction.update(perception.objects)
	_mark_stalled(path)
	# Path: the Frenet lattice nudges the reference path around things.
	var can_change := planner.can_change_on(loc.lane()) and _lane_change_cooldown <= 0.0
	if use_frenet:
		nudge = frenet.plan(path, loc, perception.objects, prediction, pos, fwd, v, odometer, delta, network, can_change)
		path.apply_offsets(nudge)
	else:
		frenet.chosen = {}
	# Speed: the behaviour layer along that path.
	behaviour.decide(pos, fwd, v, path, perception.objects, camera, loc, delta)
	_lane_change_cooldown -= delta
	var request := behaviour.lane_change_request
	var side: String = frenet.chosen.get("change", "")
	if request == "" and side != "" and v > 1.0:
		request = "obstacle" # the planner found a lane that gets us past
	if request != "" and _lane_change_cooldown <= 0.0:
		_try_lane_change(request, pos, v, side)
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
	steer = clampf(want_steer, -max_steer, max_steer)

	var target := behaviour.target_speed
	var a: float
	if target < 0.05 and v < 0.5:
		a = -3.0 # hold at standstill
		speed_pid.reset()
	else:
		a = speed_pid.step(target - v, delta)
		if behaviour.required_decel > 0.5 and target < v:
			a = minf(a, -behaviour.required_decel * 1.05)
	a = clampf(a, -max_decel, max_accel)
	var emergency := behaviour.state == Behaviour.State.EMERGENCY_BRAKE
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
	if emergency or a < accel - 4.0:
		j = 40.0 # brake hard now
	elif accel < 0.0 and a > accel:
		j = 15.0 # come off the brakes quickly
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
func _try_lane_change(kind: String, pos: Vector3, v: float, side := "") -> void:
	var lane := loc.lane()
	if not planner.can_change_on(lane):
		return
	# From a standstill (going round something) a short, tight blend.
	var length := clampf(v * 3.0, 20.0 if kind == "route" else (14.0 if v > 3.0 else 10.0), 40.0)
	var candidates := []
	if kind == "route":
		candidates = [loc.next_step().lane]
	else:
		for n in network.neighbours(lane):
			if side == "" or (side == "left") == n.left:
				candidates.push_front(n.lane)
			else:
				candidates.append(n.lane)
	for target: RoadLane in candidates:
		var off := target.curve.get_closest_offset(target.to_local(pos))
		if network.lane_length(target) - off < length + 8.0:
			continue
		if not _gap_free(target, off, v, kind != "route"):
			continue
		var replan := []
		if kind != "route":
			replan = planner.plan(target, off, goal.lane, goal.offset)
			if replan.is_empty():
				continue
		loc.change_lane(target, pos, length, replan)
		if Session.trace:
			print("   lane change (%s, planner side '%s', behaviour '%s', reason %s)" % [kind, side,
					behaviour.lane_change_request, behaviour.reason])
		_lane_change_cooldown = 3.0
		route_changed.emit()
		return


## Is `lane` clear around offset `off`? Uses every sensor return near it.
func _gap_free(lane: RoadLane, off: float, v: float, need_clear_ahead: bool) -> bool:
	var ahead := maxf(15.0, v * 1.5) + (35.0 if need_clear_ahead else 0.0)
	var samples := []
	var x := off - 45.0
	while x <= off + ahead:
		if x >= 0.0 and x <= network.lane_length(lane):
			samples.append([x - off, network.sample(lane, x)[0]])
		x += 2.0
	for id in perception.objects:
		var o: Dictionary = perception.objects[id]
		if o.cls == "building":
			continue
		for p in o.points:
			for smp in samples:
				var q: Vector3 = smp[1]
				if Vector2(q.x - p.x, q.z - p.z).length() > 1.9:
					continue
				var rel: float = smp[0]
				if rel > -8.0:
					return false # beside or ahead of us in that lane
				# behind: fine only if it isn't closing in fast
				var closing: float = o.vel.length() - v
				if closing > 0.0 and -rel / closing < 3.5:
					return false
				break
	return true
