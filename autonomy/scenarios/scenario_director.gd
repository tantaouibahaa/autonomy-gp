class_name ScenarioDirector
extends Node

## Runs one scenario: sets up its special actors (a forced signal phase, a
## jaywalker, a cut-in driver, a red-light runner...), triggers them at the
## right moment, times the run and scores it with Metrics. The scenario's
## knobs come from Scenarios.params_of(), so the fuzzer can vary them.

signal finished(result: Dictionary)

const PEDESTRIAN := preload("res://pedestrians/pedestrian.tscn")
const ScriptedWalk := preload("res://autonomy/scenarios/scripted_walk.gd")

var def := {}
var params := {}
var ego: VehicleBody3D
var city: Node3D
var network: TrafficNetwork
var metrics: Metrics
var time := 0.0
var done := false
var result := {}
var seed_value := 0

## A pedestrian waiting for the car to come close: {ped, x} (x the trigger
## point along +X) or {}.
var _ped_trigger := {}
## The scenario's scripted NPC (cut-in driver, braking lead, runner...).
var _actor: Node3D
var _actor_done := false
## What the scenario did and when: Array of "t=12.3 cut in", for the results.
var _events: PackedStringArray = []
## Closest the ego came to the scripted actor (bumper-to-body, m).
var _actor_min_dist := INF


func start(scenario: Dictionary, ego_car: VehicleBody3D, city_root: Node3D, net: TrafficNetwork,
		run_seed: int, overrides := {}) -> void:
	def = scenario
	params = Scenarios.params_of(def, overrides)
	ego = ego_car
	city = city_root
	network = net
	seed_value = run_seed
	metrics = Metrics.new()
	metrics.name = "Metrics"
	add_child(metrics)
	metrics.attach(ego, network)
	var goal_lane := city.get_node(def.goal[0]) as RoadLane
	if not ego.autopilot.set_goal(goal_lane, def.goal[1]):
		push_error("Scenario %s: no route to the goal" % def.name)
	ego.autonomous = true
	match def.name:
		"red_light":
			_set_green(city.get_node(def.start[0]) as RoadLane, params.green_left)
		"jaywalker":
			# Mid-block on Cross_S1, stepping off the right-hand kerb.
			_add_walker(Vector3(-88.0, 0.15, 60.2), Vector3(-88.0, 0.15, 37.8), params.ped_speed, params.trigger)
		"roundabout":
			var sh: float = params.npc_shift
			_spawn_npcs([["RoadManager/Ave_E2/RP_001/pF0_nF0", 30.0 + sh], ["RoadManager/Cross_N3/RP_001/pF0_nF0", 30.0 + sh],
					["RoadManager/Ave_E1/RP_001/pR0_nR0", 22.0 + sh], ["RoadManager/Ave_E2/RP_001/pF0_nF0", 5.0 + sh]])
		"highway_merge":
			var npcs := []
			# Timed to reach the merge point about when the ego car does.
			for i in 6:
				npcs.append(["RoadManager/HW_Loop/RP_007/pR2_nR2", params.npc_start + params.npc_spacing * i])
			_spawn_npcs(npcs)
		"cut_in":
			# Standing start 30 m behind the ego car in the left lane: it
			# catches up and overtakes at highway speed.
			_actor = _spawn_npcs([["RoadManager/HW_Loop/RP_004/pR0_nR0", 480.0]], "aggressive", params.cutter_factor)[0]
			if _actor:
				_actor.speed = 0.0
		"lead_brake":
			_actor = _spawn_npcs([["RoadManager/HW_Loop/RP_004/pR1_nR1", 545.0]], "normal", params.lead_factor)[0]
		"red_runner":
			# Plenty of green for the ego car; the runner is spawned on approach.
			_set_green(city.get_node(def.start[0]) as RoadLane, 14.0)
		"occluded_ped":
			# Arrive at full speed: a long green at the junction before.
			_set_green(city.get_node(def.start[0]) as RoadLane, 20.0)
			_setup_occluded_ped()
		"stalled_car":
			_actor = _spawn_npcs([["RoadManager/Corner_NW/RP_002/pR0_nR0", params.stall_at]], "normal", 1.0)[0]
			if _actor:
				_actor.stall()
				_actor.speed = 0.0


func _physics_process(delta: float) -> void:
	if done or def.is_empty():
		return
	time += delta
	_trace(delta)
	if not _ped_trigger.is_empty() and ego.global_position.x >= _ped_trigger.x:
		_ped_trigger.ped._wait = 0.0 # step off the kerb now
		_log("pedestrian steps out")
		_ped_trigger = {}
	if _actor and is_instance_valid(_actor):
		var rel: Vector3 = ego.global_transform.affine_inverse() * _actor.global_position
		var d := Vector2(maxf(absf(rel.x) - 0.95, 0.0), maxf(absf(rel.z) - 2.0, 0.0)).length()
		_actor_min_dist = minf(_actor_min_dist, d)
	if _actor and is_instance_valid(_actor) and not _actor_done:
		match def.name:
			"cut_in":
				_tick_cut_in()
			"lead_brake":
				if time >= params.trigger_time and ego.speed() > 15.0:
					_actor.brake_to(0.0, params.decel, params.hold)
					_actor_done = true
					_log("lead brakes at %.1f m/s^2" % params.decel)
	if def.name == "red_runner" and not _actor_done:
		_tick_red_runner()
	if ego.autopilot.has_arrived:
		_finish("arrived")
	elif time >= def.time_limit:
		_finish("timeout")


## The cut-in driver moves over once its rear bumper is `cut_gap` meters
## ahead of the ego's front bumper, then brakes.
func _tick_cut_in() -> void:
	var loc: Localizer = ego.autopilot.loc
	if not loc.has_route() or ego.speed() < 12.0 or _actor.lane == loc.lane() or _actor.speed <= ego.speed():
		return
	var gap: float = _actor.offset - _actor._half_length - (loc.offset + 2.0)
	# It is overtaking, so the gap grows: move over once it reaches cut_gap.
	if gap >= params.cut_gap and gap < params.cut_gap + 3.0:
		_actor.cut_in(loc.lane())
		_actor.brake_to(_actor.speed * params.slow, 3.5, 2.0)
		_actor_done = true
		_log("cut in %.1f m ahead at %.1f m/s (ego %.1f)" % [gap, _actor.speed, ego.speed()])


## When the ego car is 45 m from its stop line, put a car on the side road
## that ignores its red and reaches its own stop line `dt` seconds after the
## ego reaches its line, then turns left across the ego's path.
func _tick_red_runner() -> void:
	var loc: Localizer = ego.autopilot.loc
	if not loc.has_route():
		return
	var lane := loc.lane()
	if not lane.has_meta("stop_offset") or lane != city.get_node(def.start[0]):
		return
	var d_ego: float = lane.get_meta("stop_offset") - loc.offset
	if ego.speed() < 2.0:
		return
	var t_ego := _time_to_cover(d_ego, ego.speed(), 2.5, network.speed_limit(lane) * 0.96)
	for lane_name in ["pR0_nR0", "pR1_nR1"]:
		var side := city.get_node("RoadManager/Ave_E3/RP_001/" + lane_name) as RoadLane
		if not network.successors(side).any(func(s): return s.turn == "left"):
			continue
		var v: float = params.runner_speed
		var off: float = float(side.get_meta("stop_offset")) - v * (t_ego + params.dt)
		if off < 3.0:
			return # still too early: it would have to start before its lane does
		_actor_done = true
		var car: Node3D = _spawn_npcs([[str(city.get_path_to(side)), off]], "aggressive", v / network.speed_limit(side))[0]
		if car:
			car.ignore_signals = true
			car.prefer_turn = "left"
			car.place(network, side, off) # re-pick the turn now that prefer_turn is set
			car.speed = v
			_actor = car
			_log("red-light runner %.0f m out at %.1f m/s" % [off, v])
		return


## Seconds to drive `d` meters from `v`, accelerating at `a` up to `v_max`.
func _time_to_cover(d: float, v: float, a: float, v_max: float) -> float:
	if v >= v_max:
		return d / v
	var d_acc := (v_max * v_max - v * v) / (2.0 * a)
	if d <= d_acc:
		return (-v + sqrt(v * v + 2.0 * a * d)) / a
	return (v_max - v) / a + (d - d_acc) / v_max


func _setup_occluded_ped() -> void:
	# The parked car in Street_S's right lane, at x = -14: the pedestrian
	# waits just past its front bumper, on the far side from the ego's lane.
	var best: Node3D
	for n in city.find_children("*", "Node3D", true, false):
		if n.scene_file_path.ends_with("parked_car.tscn") and n.global_position.distance_to(Vector3(-14, 0, 156)) < 3.0:
			best = n
	var x := -11.4
	var z := 157.2
	if best:
		var cs: CollisionShape3D = best.get_node("Body/CollisionShape3D")
		var half: float = (cs.shape as BoxShape3D).size.z / 2.0
		x = best.global_position.x + half + 0.45
		z = best.global_position.z + 1.1
	_add_walker(Vector3(x, 0.02, z), Vector3(x, 0.15, 139.5), params.ped_speed, params.trigger)


## A pedestrian that crosses from `a` to `b` at `speed` once the ego car is
## `trigger` meters short of it (along +X).
func _add_walker(a: Vector3, b: Vector3, speed: float, trigger: float) -> void:
	var walk := ScriptedWalk.new()
	walk.name = "WalkPath%d" % get_child_count()
	walk.setup(a, b)
	add_child(walk)
	var ped: Node3D = PEDESTRIAN.instantiate()
	ped.network = walk
	ped.ring = 0
	ped.s = 0.0
	ped.state = ped.State.WAIT
	ped._link = walk.crossing()
	ped._wait = INF
	add_child(ped)
	ped._speed = speed
	_ped_trigger = {ped = ped, x = a.x - trigger}


func _finish(how: String) -> void:
	done = true
	var m := metrics.to_dict()
	var reached := how == "arrived"
	var failures := []
	if not reached:
		failures.append("did not reach goal")
	if m.collisions > 0:
		failures.append("%d collision(s)" % m.collisions)
	if m.red_light_violations > 0:
		failures.append("%d red-light violation(s)" % m.red_light_violations)
	if m.min_ped_distance >= 0.0 and m.min_ped_distance < Scenarios.MIN_PED_DISTANCE:
		failures.append("pedestrian too close (%.2f m)" % m.min_ped_distance)
	if m.lane_dev_max > Scenarios.MAX_LANE_DEVIATION:
		failures.append("lane deviation %.2f m" % m.lane_dev_max)
	if m.off_road_time > Scenarios.MAX_OFF_ROAD_TIME:
		failures.append("off road %.1f s" % m.off_road_time)
	result = {
		scenario = def.name,
		seed = seed_value,
		params = params,
		passed = failures.is_empty(),
		failures = failures,
		reached_goal = reached,
		time = snappedf(time, 0.01),
		route_replans = ego.autopilot.replans,
		events = _events,
		actor_min_distance = snappedf(_actor_min_dist, 0.01) if _actor_min_dist < INF else -1.0,
	}
	result.merge(m)
	finished.emit(result)


func _log(what: String) -> void:
	_events.append("t=%.1f %s" % [time, what])


## Make the light facing `lane` green with `left` seconds to go.
func _set_green(lane: RoadLane, left: float) -> void:
	var controller: TrafficLightController = lane.get_meta("signal")
	var group: int = controller.arm_group[lane.get_meta("arm")]
	for i in controller._phases.size():
		if controller._phases[i].get("green", -1) == group:
			controller._phase = i
			controller._time_left = left
			controller._apply()
			break


## Spawn NPC cars at [lane path, offset] spots; returns them (null where the
## spawn failed). With `kind` set they get that DriverProfile, drive at
## `factor` of the limit and make no lane changes of their own.
func _spawn_npcs(spots: Array, kind := "", factor := -1.0) -> Array:
	var vehicles := city.get_node("RoadManager/vehicles")
	var out := []
	for spot in spots:
		var lane := city.get_node(spot[0]) as RoadLane
		var pos: Vector3 = network.sample(lane, spot[1])[0]
		# Make room: no seeded car where a scripted one is placed.
		for other in network.cars().duplicate():
			if is_instance_valid(other) and other.global_position.distance_to(pos) < 9.0:
				network.unregister_car(other)
				other.queue_free()
		var car = vehicles.add_actor(pos, lane)
		if car:
			car.place(network, lane, spot[1])
			if kind != "":
				car.set_profile(DriverProfile.make(kind), factor)
				car.mobil_enabled = false
		out.append(car)
	if Session.trace:
		print("spawned %d scenario NPCs" % spots.size())
	return out


func _trace(delta: float) -> void:
	if Session.trace and ego.autopilot.behaviour.accel_cmd < -3.0 and fmod(time, 0.25) < delta:
		var b: Dictionary = ego.autopilot.behaviour.acc_binding
		var o: Dictionary = b.get("obj", {})
		var rel: Vector3 = ego.global_transform.affine_inverse() * o.pos if not o.is_empty() else Vector3.ZERO
		print("   brake t=%.2f cmd=%.1f v=%.1f by %s dist=%.1f v_end=%.1f obj rel=(%.1f, %.1f) vel=%s" % [time,
				ego.autopilot.behaviour.accel_cmd, ego.speed(), b.get("label", "?"), b.get("dist", b.get("s", -1)),
				b.get("v_end", -1), rel.x, rel.z, o.get("vel", Vector3.ZERO).snapped(Vector3.ONE * 0.1)])
	if Session.trace and fmod(time, 1.0) < delta:
		var ap: Autopilot = ego.autopilot
		print("t=%5.1f pos=%s v=%5.2f tgt=%5.2f a=%+.2f cmd=%+.2f st=%s (%s) sup=%s hd=%.0f slot=%.1f/%.1f lane=%s off=%.1f err=%.2f objs=%d" % [time,
				ego.global_position.snapped(Vector3.ONE * 0.1), ego.speed(), ap.behaviour.target_speed, ap.accel,
				ap.behaviour.accel_cmd, ap.behaviour.state_name(), ap.behaviour.reason, ap.supervisor.mode_name(),
				rad_to_deg(ap.heading_error), minf(ap._slot_accel, 9), minf(ap.behaviour.merge_slot_accel, 9),
				ap.loc.lane().name if ap.loc.has_route() else "-", ap.loc.offset, ap.loc.lane_error, ap.perception.objects.size()])
		if ap.ekf and ap.use_ekf:
			var tf := ego.global_basis.z
			print("   ekf: pos err %.2f m, heading err %.1f deg, bias %.4f, rejected %d, P %.3f" % [
					Vector2(ap.ekf.pos().x - ego.global_position.x, ap.ekf.pos().z - ego.global_position.z).length(),
					rad_to_deg(wrapf(ap.ekf.x[2] - atan2(tf.z, tf.x), -PI, PI)), ap.ekf.x[3], ap.ekf.rejected, ap.ekf.P[0][0]])
		if not ap.frenet.chosen.is_empty():
			print("   frenet: d0=%.2f d_end=%.2f s_end=%.0f change=%s cost=%.1f blocked_at=%.0f" % [ap.frenet.chosen.d0,
					ap.frenet.chosen.d_end, ap.frenet.chosen.s_end, ap.frenet.chosen.change, ap.frenet.chosen.cost, ap.frenet.chosen.get("blocked_at", -1)])
		if ap.path:
			print("   events: ", ap.path.events.map(func(e): return "%s@%.0f" % [e.kind, e.s]), " route: ", ap.loc.route.slice(ap.loc.idx, ap.loc.idx + 4).map(func(r): return "%s/%s:%s" % [r.lane.get_parent().name, r.lane.name, r.kind]))
	if Session.trace_from >= 0.0 and time >= Session.trace_from and Engine.get_physics_frames() % 6 == 0:
		var inv := ego.global_transform.affine_inverse()
		var lines := []
		for id in ego.perception.objects:
			var o: Dictionary = ego.perception.objects[id]
			var rel: Vector3 = inv * o.pos
			if o.cls != "building" and rel.length() < 25.0:
				lines.append("%s(%.1f,%.1f v=%.1f,%.1f n=%d)" % [o.cls.left(3), rel.x, rel.z, o.vel.x, o.vel.z, o.points.size()])
		var truth := []
		for c in city.get_node("RoadManager/vehicles").get_children():
			var rel: Vector3 = inv * c.global_position
			if rel.length() < 15.0:
				truth.append("(%.1f,%.1f %s %.1f)" % [rel.x, rel.z, c.blocked_by, c.speed])
		print("  %.2f v=%.2f st=%s tgt=%.2f | seen %s | npcs %s" % [time, ego.speed(), ego.autopilot.behaviour.state_name(), ego.autopilot.behaviour.target_speed, " ".join(lines), " ".join(truth)])
