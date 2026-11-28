extends Node3D

## NPC traffic car. Drives along the TrafficNetwork lane graph with the
## Intelligent Driver Model (IDM) for car following and MOBIL for
## discretionary lane changes, each car with its own DriverProfile (calm,
## normal, aggressive). It obeys traffic lights (aggressive drivers sometimes
## push through a fresh red), yields at roundabouts, keeps its distance to
## anything in its path (cars, pedestrians, obstacles, the ego car) and changes
## lane around parked cars or road works.
##
## Scenarios can script it: brake_to() (a hard stop), stall(),
## cut_in() (a forced lane change), ignore_signals and prefer_turn.
##
## Movement is kinematic: the car is placed on its lane every physics frame
## and its AnimatableBody3D pushes physics bodies.

## Car models to pick from at random. Kenney models face +Z.
@export var models: Array[PackedScene] = []
@export var model_scale := 1.5
@export var max_decel := 8.0
## Lateral acceleration allowed in curves, m/s^2.
@export var curve_accel := 4.0
## Chance to take an off-ramp when passing one in the right lane.
@export var exit_chance := 0.35
## Driving style; a random one is picked when left empty.
@export var profile: DriverProfile

const PROBE_MASK := 2 | 4 | 8 # vehicles, pedestrians, obstacles
const PROBE_RADIUS := 1.1
const PROBE_STEPS := [3.0, 5.5, 8.5, 12.0, 16.0, 21.0, 27.0, 34.0, 42.0, 51.0, 60.0, 70.0]
const LANE_CHANGE_TIME := 1.6
const EGO_HALF_LENGTH := 2.0
## Seconds between MOBIL lane-change checks.
const MOBIL_PERIOD := 1.0

@onready var agent: RoadLaneAgent = %road_lane_agent
@onready var body: AnimatableBody3D = $Body

var network: TrafficNetwork
var lane: RoadLane
var offset := 0.0
var speed := 0.0
## Acceleration this frame, m/s^2.
var accel := 0.0
## What stopped the car this frame: "", "light", "yield", "car", "pedestrian", "obstacle".
var blocked_by := ""
## Scripted: drive through red lights (a red-light runner).
var ignore_signals := false
## Scripted: take this kind of turn ("left", "right", "straight") when there is a choice.
var prefer_turn := ""
## Lane changes so far (MOBIL or around obstacles), for debugging.
var lane_changes := 0
## Discretionary (MOBIL) lane changes; scenarios switch them off for their actors.
var mobil_enabled := true

var _next := {} # chosen successor of the current lane
var _speed_factor := 1.0
var _half_length := 2.2
var _blocked_time := 0.0
var _lateral := Vector3.ZERO # leftover sideways offset after a lane change
var _query := PhysicsShapeQueryParameters3D.new()
var _mobil_timer := 0.0
var _running_red := false
var _last_light := -1
## Scripted braking: {v, decel, hold, until} or {}.
var _brake := {}
var _stalled := false


func _ready() -> void:
	if not models.is_empty():
		var model: Node3D = models.pick_random().instantiate()
		model.scale = Vector3.ONE * model_scale
		model.rotation.y = PI # cars drive along -Z
		add_child(model)
		_fit_body(model)
	if profile == null:
		profile = DriverProfile.random()
	_speed_factor = randf_range(profile.speed_factor.x, profile.speed_factor.y)
	_mobil_timer = randf() * MOBIL_PERIOD
	var sphere := SphereShape3D.new()
	sphere.radius = PROBE_RADIUS
	_query.shape = sphere
	_query.collision_mask = PROBE_MASK
	_query.exclude = [body.get_rid()]


## Put the car on `new_lane` at `new_offset` (meters from the lane start).
func place(new_network: TrafficNetwork, new_lane: RoadLane, new_offset: float) -> void:
	network = new_network
	_enter_lane(new_lane, new_offset)
	speed = network.speed_limit(lane) * 0.5
	_update_transform(0.0)


## Change driving style (and the speed this driver aims for).
func set_profile(p: DriverProfile, factor := -1.0) -> void:
	profile = p
	_speed_factor = factor if factor > 0.0 else randf_range(p.speed_factor.x, p.speed_factor.y)


## Scripted: slow to `v` at `decel` m/s^2, hold there `hold` seconds, then drive on.
func brake_to(v: float, decel: float, hold := 3.0) -> void:
	_brake = {v = v, decel = decel, hold = hold, reached = -1.0}


## Scripted: stop and never move again (a broken-down car).
func stall() -> void:
	_stalled = true


## Scripted: change into `target` now, whatever the gap.
func cut_in(target: RoadLane) -> void:
	var off: float = target.curve.get_closest_offset(target.to_local(global_position))
	_change_to(target, off)


## Desired speed on the current lane, m/s.
func desired_speed() -> float:
	return network.speed_limit(lane) * _speed_factor if network and lane else 10.0


func _physics_process(delta: float) -> void:
	if lane == null or not is_instance_valid(lane):
		return
	accel = _accel(delta)
	speed = maxf(speed + accel * delta, 0.0)

	if _blocked_time > 1.5:
		_try_lane_change()
	_mobil_timer -= delta
	if _mobil_timer <= 0.0 and mobil_enabled:
		_mobil_timer = MOBIL_PERIOD
		_mobil()

	var old_offset := offset
	offset += speed * delta
	for d in network.diverges(lane):
		if d.at > old_offset and d.at <= offset and randf() < exit_chance:
			_change_to(d.lane, offset - d.at)
			break
	while lane and offset > network.lane_length(lane):
		var overflow := offset - network.lane_length(lane)
		if _next.is_empty():
			offset = network.lane_length(lane)
			speed = 0.0
			break
		_enter_lane(_next.lane, _next.offset + overflow)
	_update_transform(delta)


## IDM acceleration: free road towards the desired speed (lower in curves),
## with a virtual standing car at stop lines, and the real leader.
func _accel(delta: float) -> float:
	blocked_by = ""
	if _stalled:
		blocked_by = "stalled"
		return -max_decel
	var v := speed
	var v0 := desired_speed()

	# Slow down for curves ahead.
	var here: Array = _path_point(0.0)
	for look in [8.0, 16.0, 30.0]:
		var ahead: Array = _path_point(look)
		var angle := acos(clampf(here[1].dot(ahead[1]), -1.0, 1.0))
		if angle > 0.05:
			var v_curve := sqrt(curve_accel * look / angle)
			# Reach the curve speed by the time we get there.
			v0 = minf(v0, sqrt(v_curve * v_curve + 2.0 * profile.comfort_decel * maxf(look - 8.0, 0.0)))
	var a := profile.idm(v, v0, INF, 0.0)

	# Traffic light: a virtual standing car on the stop line.
	if lane.has_meta("signal") and not ignore_signals:
		var controller: TrafficLightController = lane.get_meta("signal")
		var stop_at: float = lane.get_meta("stop_offset")
		var dist := stop_at - offset
		if dist > -0.5:
			var light: int = controller.get_state(lane.get_meta("arm"))
			if light == TrafficLightController.Light.RED and _last_light != light \
					and dist < v * 2.0 and randf() < profile.red_run_chance:
				_running_red = true # it just turned red and we're nearly there: floor it
			_last_light = light
			var can_stop := dist > v * v / (2.0 * profile.comfort_decel) - 1.0
			var stop := light == TrafficLightController.Light.RED \
					or (light == TrafficLightController.Light.YELLOW and can_stop)
			if stop and not _running_red:
				a = minf(a, profile.idm(v, v0, dist - 0.5 + profile.min_gap, 0.0))
				if v < 0.5:
					blocked_by = "light"

	# Roundabout entry: wait while cars circulate near our entry point.
	if lane.has_meta("yield_at"):
		var dist := network.lane_length(lane) - offset
		if dist < 14.0 and _occupied(_path_point(dist + 6.0)[0], 6.0, 2):
			a = minf(a, profile.idm(v, v0, dist - 2.0 + profile.min_gap, 0.0))
			if v < 0.5:
				blocked_by = "yield"

	# The leader: anything in our path.
	var lead := _leader()
	if not lead.is_empty():
		a = minf(a, profile.idm(v, v0, lead.gap, lead.v))
		if v < 0.5:
			blocked_by = lead.kind

	# Scripted hard braking.
	if not _brake.is_empty():
		if v > _brake.v + 0.1:
			a = minf(a, -_brake.decel)
		else:
			if _brake.reached < 0.0:
				_brake.reached = 0.0
			_brake.reached += delta
			a = minf(a, (_brake.v - v) * 2.0)
			if _brake.reached > _brake.hold:
				_brake = {}

	if blocked_by == "obstacle" and v < 1.0:
		_blocked_time += delta
	else:
		_blocked_time = 0.0
	return clampf(a, -max_decel, profile.max_accel)


## Nearest thing on our path: {gap (bumper to bumper), v (its speed along
## our heading), kind} or {}.
func _leader() -> Dictionary:
	var reach := maxf(15.0, speed * speed / (2.0 * profile.comfort_decel) + speed * profile.time_headway + 15.0)
	var fwd := -global_basis.z
	for step in PROBE_STEPS:
		if step > reach:
			break
		_query.transform = Transform3D(Basis.IDENTITY, _path_point(step)[0] + Vector3.UP * 0.9)
		var hits := get_world_3d().direct_space_state.intersect_shape(_query, 4)
		if hits.is_empty():
			continue
		var collider: Object = hits[0].collider
		var other := collider as Node3D
		var kind := "car"
		var v_lead := 0.0
		var other_half := 0.5
		if collider.is_in_group("obstacles"):
			kind = "obstacle"
			other_half = 2.2 if collider.is_in_group("vehicles") else 0.4
		elif collider.is_in_group("pedestrians"):
			kind = "pedestrian"
			other_half = 0.3
		elif collider is VehicleBody3D:
			v_lead = (collider as VehicleBody3D).linear_velocity.dot(fwd)
			other_half = EGO_HALF_LENGTH
		elif other and other.get_parent() and "speed" in other.get_parent():
			var car: Node3D = other.get_parent()
			v_lead = car.speed * (-car.global_basis.z).dot(fwd)
			other_half = car._half_length
			if car.blocked_by == "stalled":
				kind = "obstacle" # broken down: go round it
		# The probe only says "somewhere in this sphere": measure the real gap.
		var gap: float = step - PROBE_RADIUS - _half_length
		if other:
			var d := (other.global_position - global_position)
			d.y = 0.0
			gap = maxf(minf(d.length() - _half_length - other_half, step + PROBE_RADIUS - _half_length), 0.0)
		return {gap = gap, v = maxf(v_lead, 0.0), kind = kind}
	return {}


## MOBIL: change lanes when it pays off for us more than it costs the car we
## cut in front of (weighted by politeness), and only if that car would not
## have to brake harder than profile.safe_decel.
func _mobil() -> void:
	if _stalled or not _brake.is_empty() or _lateral.length() > 0.3 or speed < 3.0:
		return
	if lane.has_meta("turn") or network._junction_of(lane) != null:
		return
	if network.lane_length(lane) - offset < 30.0:
		return
	var v0 := desired_speed()
	var lead := _lane_neighbours(lane, offset)
	var a_now := profile.idm(speed, v0, lead.lead_gap, lead.lead_v)
	var best := {}
	var best_gain := 0.0
	for n in network.neighbours(lane):
		var target: RoadLane = n.lane
		# No changing into a lane that is about to merge (or be merged into).
		if _merges_with(target) or (network.merges_at_end(target) \
				and network.lane_length(target) - _target_offset(target) < 120.0):
			continue
		var off: float = target.curve.get_closest_offset(target.to_local(global_position))
		if network.lane_length(target) - off < 30.0:
			continue
		var nb := _lane_neighbours(target, off)
		if nb.lead_gap < 1.5 or nb.follow_gap < 1.5:
			continue
		var a_new := profile.idm(speed, v0, nb.lead_gap, nb.lead_v)
		var gain := a_new - a_now
		if nb.follow_v >= 0.0:
			# The new follower: IDM with its old leader vs with us in front.
			var f_v0 := network.speed_limit(target)
			var follower_after := profile.idm(nb.follow_v, f_v0, nb.follow_gap, speed)
			if follower_after < -profile.safe_decel:
				continue
			var follower_before := profile.idm(nb.follow_v, f_v0,
					nb.follow_gap + 2.0 * _half_length + nb.lead_gap, nb.lead_v)
			gain += profile.politeness * (follower_after - follower_before)
		# Keep right unless passing.
		gain += -profile.keep_right if n.left else profile.keep_right
		if gain > profile.change_threshold and gain > best_gain:
			best_gain = gain
			best = {lane = target, offset = off}
	if not best.is_empty():
		_change_to(best.lane, best.offset)


func _target_offset(target: RoadLane) -> float:
	return target.curve.get_closest_offset(target.to_local(global_position))


## True if `target` and our lane run into the same lane (an on-ramp taper):
## nobody changes into or out of a lane that is about to merge anyway.
func _merges_with(target: RoadLane) -> bool:
	for a in network.successors(lane):
		for b in network.successors(target):
			if a.lane == b.lane:
				return true
	return false


## Leader and follower around `off` on `target`, from every car and the ego:
## {lead_gap, lead_v, follow_gap, follow_v (-1 if none)}.
func _lane_neighbours(target: RoadLane, off: float) -> Dictionary:
	var out := {lead_gap = INF, lead_v = 0.0, follow_gap = INF, follow_v = -1.0}
	var me := global_position
	var others: Array = get_tree().get_nodes_in_group("cars")
	others.append_array(get_tree().get_nodes_in_group("ego"))
	for c in others:
		if c == self or not c.visible:
			continue
		var p: Vector3 = c.global_position
		if p.distance_squared_to(me) > 90.0 * 90.0:
			continue
		var o: float = target.curve.get_closest_offset(target.to_local(p))
		var q: Vector3 = network.sample(target, o)[0]
		if Vector2(q.x - p.x, q.z - p.z).length() > 2.2:
			continue
		var half: float = c._half_length if "_half_length" in c else EGO_HALF_LENGTH
		var v: float = c.speed if not c is VehicleBody3D else c.linear_velocity.length()
		if o >= off:
			var gap: float = o - off - _half_length - half
			if gap < out.lead_gap:
				out.lead_gap = gap
				out.lead_v = v
		else:
			var gap: float = off - o - _half_length - half
			if gap < out.follow_gap:
				out.follow_gap = gap
				out.follow_v = v
	return out


func _occupied(pos: Vector3, radius: float, mask: int) -> bool:
	var q := PhysicsShapeQueryParameters3D.new()
	var s := SphereShape3D.new()
	s.radius = radius
	q.shape = s
	q.collision_mask = mask
	q.exclude = [body.get_rid()]
	q.transform = Transform3D(Basis.IDENTITY, pos + Vector3.UP)
	return not get_world_3d().direct_space_state.intersect_shape(q, 1).is_empty()


## Point and direction `dist` meters ahead along the route.
func _path_point(dist: float) -> Array:
	var l := lane
	var o := offset + dist
	var next := _next
	for _hop in 4:
		var len := network.lane_length(l)
		if o <= len or next.is_empty():
			break
		o = o - len + next.offset
		l = next.lane
		var options := network.npc_successors(l)
		next = options[0] if not options.is_empty() else {}
	return network.sample(l, o)


func _enter_lane(new_lane: RoadLane, new_offset: float) -> void:
	lane = new_lane
	offset = new_offset
	_running_red = false
	_last_light = -1
	agent.assign_lane(lane)
	var options := network.npc_successors(lane)
	if options.is_empty() or (prefer_turn != "" and not options.any(func(o): return o.turn == prefer_turn)):
		options = network.successors(lane)
	_next = _pick(options)


func _pick(options: Array) -> Dictionary:
	if options.is_empty():
		return {}
	if prefer_turn != "":
		for o in options:
			if o.turn == prefer_turn:
				return o
	var total := 0.0
	for o in options:
		total += 2.0 if o.turn == "straight" else 1.0
	var r := randf() * total
	for o in options:
		r -= 2.0 if o.turn == "straight" else 1.0
		if r <= 0.0:
			return o
	return options[-1]


func _try_lane_change() -> void:
	for n in network.neighbours(lane):
		var off: float = n.lane.curve.get_closest_offset(n.lane.to_local(global_position))
		# Room beside us (and just ahead: never pull into someone's flank),
		# and nobody coming up close behind in that lane.
		var free := true
		for back in [-5.0, 0.0, 8.0, 16.0]:
			if _occupied(network.sample(n.lane, off - back)[0], 2.2, 2):
				free = false
		if free:
			_change_to(n.lane, off)
			_blocked_time = 0.0
			return


func _change_to(new_lane: RoadLane, new_offset: float) -> void:
	var before := global_position
	_enter_lane(new_lane, new_offset)
	_lateral = before - network.sample(lane, offset)[0]
	lane_changes += 1


func _update_transform(delta: float) -> void:
	if delta > 0.0:
		_lateral = _lateral.move_toward(Vector3.ZERO, delta * maxf(_lateral.length(), 1.0) / LANE_CHANGE_TIME * 1.5)
	var here: Array = _path_point(0.0)
	var ahead: Array = _path_point(2.5)
	var pos: Vector3 = here[0] + _lateral
	var look: Vector3 = ahead[0] + _lateral * 0.5
	global_position = pos
	if not pos.is_equal_approx(look):
		look_at(look, Vector3.UP)


## Size the collision box to the model.
func _fit_body(model: Node3D) -> void:
	var box := AABB()
	var first := true
	for mi in model.find_children("*", "MeshInstance3D", true, false):
		var a: AABB = (global_transform.affine_inverse() * mi.global_transform) * mi.mesh.get_aabb()
		box = a if first else box.merge(a)
		first = false
	if first:
		return
	var shape := BoxShape3D.new()
	shape.size = box.size
	var cs: CollisionShape3D = body.get_node("CollisionShape3D")
	cs.shape = shape
	cs.position = box.get_center()
	_half_length = box.size.z / 2.0
