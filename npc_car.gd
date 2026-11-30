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
## (its RigidBody3D is frozen in kinematic mode). When it hits something
## (TrafficNetwork finds the overlap) it crash()es: the body unfreezes with
## the car's velocity and real mass, slides to a stop on scrubbing tyres
## and stays where it ends up, hazard lights on, a wreck other traffic has
## to get round. In free driving the wreck is towed (removed) after a while.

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
const PROBE_STEPS := [3.0, 5.5, 8.5, 12.0, 16.0, 21.0, 27.0, 34.0, 42.0, 51.0, 60.0, 70.0, 82.0, 96.0, 112.0, 130.0]
const LANE_CHANGE_TIME := 1.6
const EGO_HALF_LENGTH := 2.0
## Seconds between MOBIL lane-change checks.
const MOBIL_PERIOD := 1.0
## Physics ticks between leader searches.
const LEADER_EVERY := 3
const VEHICLE_KINDS: PackedStringArray = ["car", "ego", "parked"]

@onready var agent: RoadLaneAgent = %road_lane_agent
@onready var body: RigidBody3D = $Body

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
var _half_width := 0.95
var _box_center := Vector3(0, 0.75, 0)
var _blocked_time := 0.0
var _lateral := Vector3.ZERO # leftover sideways offset after a lane change
var _mobil_timer := 0.0
var _running_red := false
var _last_light := -1
## Scripted braking: {v, decel, hold, until} or {}.
var _brake := {}
var _stalled := false
var _curve_v0 := INF
var _lead := {}
var _leader_timer := 0
var _curve_timer := 0.0
## Crashed: no longer driving (see crash()).
var wrecked := false
## Kerb weight by model, kg (typical for each class).
const MASSES := {"sedan": 1450.0, "suv": 2000.0, "suv-luxury": 2300.0, "taxi": 1500.0, "van": 2200.0,
		"police": 1800.0, "hatchback-sports": 1250.0, "delivery": 3500.0}
## Tyre scrub on a wreck sliding sideways or with locked wheels, m/s^2.
const SCRUB_DECEL := 6.0
## Seconds a wreck stays in free driving before it is towed.
const TOW_AFTER := 90.0
var _model: Node3D
var _brake_lit := false
var _prev_pos := Vector3.ZERO
var _prev_yaw := 0.0
var _vel := Vector3.ZERO
var _yaw_rate := 0.0
var _rest := 0.0
var _wreck_time := 0.0
var _hazards: Array[MeshInstance3D] = []


func _ready() -> void:
	if not models.is_empty():
		var scene: PackedScene = models.pick_random()
		var model: Node3D = scene.instantiate()
		body.mass = MASSES.get(scene.resource_path.get_file().get_basename(), 1500.0)
		_model = model
		model.scale = Vector3.ONE * model_scale
		model.rotation.y = PI # cars drive along -Z
		add_child(model)
		CarLook.apply(model, scene.resource_path.get_file().get_basename(), get_instance_id())
		for gi: GeometryInstance3D in model.find_children("*", "GeometryInstance3D", true, false):
			gi.visibility_range_end = 380.0
			gi.visibility_range_end_margin = 20.0
			gi.visibility_range_fade_mode = GeometryInstance3D.VISIBILITY_RANGE_FADE_SELF
		_fit_body(model)
	if profile == null:
		profile = DriverProfile.random()
	_speed_factor = randf_range(profile.speed_factor.x, profile.speed_factor.y)
	_mobil_timer = randf() * MOBIL_PERIOD
	_leader_timer = get_index() % LEADER_EVERY


## Put the car on `new_lane` at `new_offset` (meters from the lane start).
func place(new_network: TrafficNetwork, new_lane: RoadLane, new_offset: float) -> void:
	network = new_network
	network.register_car(self)
	_enter_lane(new_lane, new_offset)
	speed = network.speed_limit(lane) * 0.5
	_update_transform(0.0)
	_prev_pos = global_position
	_prev_yaw = global_rotation.y
	reset_physics_interpolation()


func _exit_tree() -> void:
	if network:
		network.unregister_car(self)


## Put this car into TrafficNetwork's actor grid as an oriented box.
func add_to_actors(set: TrafficNetwork.ActorSet) -> void:
	var xf := global_transform
	var f := -xf.basis.z
	f.y = 0.0
	set.add(xf * _box_center, f.normalized(), _half_length, _half_width, "car", self, self)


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


## World velocity this tick (driving: from the lane motion; wrecked: the body's).
func velocity() -> Vector3:
	return body.linear_velocity if wrecked and not body.freeze else (_vel if not wrecked else Vector3.ZERO)


func _physics_process(delta: float) -> void:
	if wrecked:
		_wreck_tick(delta)
		return
	if lane == null or not is_instance_valid(lane):
		return
	var t0 := Prof.begin()
	accel = _accel(delta)
	speed = maxf(speed + accel * delta, 0.0)

	if _blocked_time > 1.5:
		_try_lane_change()
	_mobil_timer -= delta
	if _mobil_timer <= 0.0 and mobil_enabled:
		_mobil_timer = MOBIL_PERIOD
		var t1 := Prof.begin()
		_mobil()
		Prof.end("npc.mobil", t1)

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
	var braking := accel < -1.2 or (speed < 0.3 and blocked_by != "")
	if braking != _brake_lit and _model:
		_brake_lit = braking
		CarLook.set_brake(_model, braking)
	var t1 := Prof.begin()
	_update_transform(delta)
	if delta > 0.0:
		var yaw := global_rotation.y
		_vel = (global_position - _prev_pos) / delta
		_yaw_rate = wrapf(yaw - _prev_yaw, -PI, PI) / delta
		_prev_pos = global_position
		_prev_yaw = yaw
	Prof.end("npc.move", t1)
	Prof.end("npc", t0)


## IDM acceleration: free road towards the desired speed (lower in curves),
## with a virtual standing car at stop lines, and the real leader.
func _accel(delta: float) -> float:
	blocked_by = ""
	if _stalled:
		blocked_by = "stalled"
		return -max_decel
	var v := speed
	var v0 := desired_speed()

	# Slow down for curves ahead (re-measured 10 times a second).
	var t0 := Prof.begin()
	_curve_timer -= delta
	if _curve_timer <= 0.0:
		_curve_timer = 0.1
		_curve_v0 = INF
		var here: Array = _path_point(0.0)
		for look in [8.0, 16.0, 30.0]:
			var ahead: Array = _path_point(look)
			var angle := acos(clampf(here[1].dot(ahead[1]), -1.0, 1.0))
			if angle > 0.05:
				var v_curve := sqrt(curve_accel * look / angle)
				# Reach the curve speed by the time we get there.
				_curve_v0 = minf(_curve_v0, sqrt(v_curve * v_curve + 2.0 * profile.comfort_decel * maxf(look - 8.0, 0.0)))
	v0 = minf(v0, _curve_v0)
	var a := profile.idm(v, v0, INF, 0.0)
	Prof.end("npc.curve", t0)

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
		if dist < 14.0 and _occupied(_path_pos(dist + 6.0), 6.0):
			a = minf(a, profile.idm(v, v0, dist - 2.0 + profile.min_gap, 0.0))
			if v < 0.5:
				blocked_by = "yield"

	# The leader: anything in our path.
	# Merges (on-ramps): zip. Whoever reaches the join first leads.
	var zip := _merge_leader()
	if not zip.is_empty():
		a = minf(a, profile.idm(v, v0, zip.gap, zip.v))
		if v < 0.5:
			blocked_by = "yield"

	# The leader is searched 20 times a second (staggered over the cars) and
	# its gap carried forward with the closing speed in between.
	t0 = Prof.begin()
	_leader_timer -= 1
	if _leader_timer <= 0:
		_leader_timer = LEADER_EVERY
		_lead = _leader()
	elif not _lead.is_empty():
		_lead.gap = maxf(_lead.gap - (v - _lead.v) * delta, 0.0)
	var lead := _lead
	Prof.end("npc.leader", t0)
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


## Zipper merge: the car that reaches the join point first goes first; the
## other follows it in. Returns a virtual leader {gap, v} or {}.
func _merge_leader() -> Dictionary:
	var info := network.merge_info(lane, offset)
	if info.is_empty() and not _next.is_empty():
		# The join may be on the next lane already: look one lane ahead.
		info = network.merge_info(_next.lane, _next.offset)
		if not info.is_empty():
			info.to_join += network.lane_length(lane) - offset
	if info.is_empty():
		return {}
	var mine: float = info.to_join
	if mine > 70.0 or mine < -2.0 * _half_length:
		return {}
	var best := {}
	for other in network.merge_partners(info):
		var o: Dictionary = other
		if o.node == self:
			continue
		var theirs: float = o.to_join
		# They are ahead in merge order (ties: the through lane goes first).
		if theirs < mine - 0.5 or (absf(theirs - mine) <= 0.5 and not info.ramp):
			var gap: float = mine - theirs - _half_length - o.half
			if best.is_empty() or gap < best.gap:
				best = {gap = maxf(gap, 0.05), v = o.v}
	return best


## Nearest thing on our path: {gap (bumper to bumper), v (its speed along
## our heading), kind} or {}.
func _leader() -> Dictionary:
	var reach := maxf(15.0, speed * speed / (2.0 * profile.comfort_decel) + speed * profile.time_headway + 15.0)
	var fwd := -global_basis.z
	for step in PROBE_STEPS:
		if step > reach:
			break
		var hit := network.actor_near(_path_pos(step) + Vector3.UP * 0.9, PROBE_RADIUS, self)
		if hit.is_empty():
			continue
		var other: Node3D = hit.node
		var kind := "car"
		var v_lead := 0.0
		var other_half := 0.5
		match hit.kind:
			"obstacle", "parked":
				kind = "obstacle"
				other_half = 2.2 if hit.kind == "parked" else 0.4
			"pedestrian":
				kind = "pedestrian"
				other_half = 0.3
			"ego":
				v_lead = (other as VehicleBody3D).linear_velocity.dot(fwd)
				other_half = EGO_HALF_LENGTH
			_:
				var car: Node3D = hit.car
				v_lead = car.speed * (-car.global_basis.z).dot(fwd)
				other_half = car._half_length
				if car.blocked_by == "stalled" or car.wrecked:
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
	var others: Array = network.cars().duplicate()
	others.append_array(get_tree().get_nodes_in_group("ego"))
	for c: Node3D in others:
		if c == self or not is_instance_valid(c) or not c.visible:
			continue
		var p: Vector3 = c.global_position
		if p.distance_squared_to(me) > 90.0 * 90.0:
			continue
		var o: float = target.curve.get_closest_offset(target.to_local(p))
		var q: Vector3 = network.point_at(target, o)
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


## Any vehicle (NPC, ego, parked car) within `radius` of `pos`?
func _occupied(pos: Vector3, radius: float) -> bool:
	return not network.actor_near(pos + Vector3.UP, radius, self, VEHICLE_KINDS).is_empty()


## Point and direction `dist` meters ahead along the route.
func _path_point(dist: float) -> Array:
	var at := _route_at(dist)
	return network.sample(at[0], at[1])


## Just the point `dist` meters ahead along the route.
func _path_pos(dist: float) -> Vector3:
	var at := _route_at(dist)
	return network.point_at(at[0], at[1])


## [lane, offset] `dist` meters ahead along the route.
func _route_at(dist: float) -> Array:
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
	return [l, o]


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
			if _occupied(network.point_at(n.lane, off - back), 2.2):
				free = false
		# Pulling out slowly: whoever comes up behind in that lane must be
		# able to slow for us comfortably (MOBIL's safety criterion).
		if free:
			var nb := _lane_neighbours(n.lane, off)
			if nb.follow_v >= 0.0:
				var after := profile.idm(nb.follow_v, network.speed_limit(n.lane), nb.follow_gap, speed)
				free = nb.follow_gap > 2.0 and after > -profile.safe_decel
			free = free and nb.lead_gap > 2.0
		if free:
			_change_to(n.lane, off)
			_blocked_time = 0.0
			return


func _change_to(new_lane: RoadLane, new_offset: float) -> void:
	var before := global_position
	_enter_lane(new_lane, new_offset)
	_lateral = before - network.sample(lane, offset)[0]
	lane_changes += 1
	_leader_timer = 0 # look again in the new lane next tick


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
	_half_width = box.size.x / 2.0
	_box_center = box.get_center()


# --- crashes ---------------------------------------------------------------------

## Hit something: stop driving and become a real rigid body carrying the
## car's velocity (TrafficNetwork calls this; `other_velocity` is what it hit).
func crash(other_velocity := Vector3.ZERO) -> void:
	if wrecked:
		return
	wrecked = true
	blocked_by = "stalled"
	speed = 0.0
	var v := _vel
	# The body leaves the lane-following root behind and takes the model with it.
	body.top_level = true
	if _model:
		_model.reparent(body)
	body.collision_mask = 1 | 2 | 8 | 16
	body.center_of_mass_mode = RigidBody3D.CENTER_OF_MASS_MODE_CUSTOM
	body.center_of_mass = Vector3(0.0, 0.45, 0.0)
	var mat := PhysicsMaterial.new()
	mat.friction = 0.7
	mat.bounce = 0.05
	body.physics_material_override = mat
	body.angular_damp = 1.5
	body.freeze = false
	body.linear_velocity = v
	body.angular_velocity = Vector3(0.0, _yaw_rate, 0.0)
	_add_hazards()
	if DisplayServer.get_name() != "headless":
		CrashFx.spawn(body, (v - other_velocity).length())


func _wreck_tick(delta: float) -> void:
	_wreck_time += delta
	# The lane-following root follows the body (other code reads its pose).
	global_transform = body.global_transform
	if not body.freeze:
		var vh := body.linear_velocity
		vh.y = 0.0
		var s := vh.length()
		if s > 0.05:
			# Tyres scrubbing: a deceleration of SCRUB_DECEL, never reversing.
			var dv := minf(SCRUB_DECEL * delta, s)
			body.apply_central_impulse(-vh / s * dv * body.mass)
		if s < 0.2 and body.angular_velocity.length() < 0.15:
			_rest += delta
			if _rest > 1.5:
				# At rest: a static wreck from now on (cheap, and immovable
				# unless something heavier hits it hard, which we ignore).
				body.freeze_mode = RigidBody3D.FREEZE_MODE_STATIC
				body.freeze = true
		else:
			_rest = 0.0
	var on := fmod(_wreck_time, 1.0) < 0.5
	for h in _hazards:
		h.visible = on
	if _wreck_time > TOW_AFTER and Session.config.mode == "free":
		var seeder := get_tree().get_first_node_in_group("traffic_seeder")
		if seeder:
			seeder.respawn_one()
		queue_free()


## Amber blinkers at the four corners of the model (looks only).
func _add_hazards() -> void:
	if DisplayServer.get_name() == "headless":
		return
	var mat := StandardMaterial3D.new()
	mat.albedo_color = Color(1.0, 0.55, 0.05)
	mat.emission_enabled = true
	mat.emission = Color(1.0, 0.5, 0.0)
	mat.emission_energy_multiplier = 6.0
	var mesh := BoxMesh.new()
	mesh.size = Vector3(0.22, 0.12, 0.08)
	mesh.material = mat
	for sx in [-1.0, 1.0]:
		for sz in [-1.0, 1.0]:
			var mi := MeshInstance3D.new()
			mi.mesh = mesh
			mi.cast_shadow = GeometryInstance3D.SHADOW_CASTING_SETTING_OFF
			mi.position = _box_center + Vector3(sx * (_half_width - 0.15), 0.05, sz * (_half_length + 0.02))
			body.add_child(mi)
			_hazards.append(mi)
