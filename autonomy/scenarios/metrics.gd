class_name Metrics
extends Node

## Ground-truth scoring of a drive. Unlike the autopilot, this reads the
## simulator directly: actual signal states, actual pedestrian positions.

var collisions := 0
var collision_log: Array = []
var red_light_violations := 0
var min_ped_distance := INF
var lane_dev_max := 0.0
var lane_dev_mean := 0.0
var jerk_rms := 0.0
var jerk_max := 0.0
var max_decel := 0.0
var distance := 0.0
var time := 0.0
var states := {} # state name -> seconds
## Smallest time-to-collision with anything ahead on the planned path, s.
var min_ttc := INF
## Seconds spent with a time-to-collision under TTC_CRITICAL.
var ttc_critical_time := 0.0
## Seconds spent closer to a same-direction lead than RSS allows.
var rss_violation_time := 0.0
## Smallest gap / RSS safe gap seen (below 1 means a violation).
var rss_min_ratio := INF
## Braking events harder than HARD_BRAKE m/s^2.
var hard_brakes := 0
## Localization: EKF position error, m.
var loc_err_mean := 0.0
var loc_err_max := 0.0
## Perception, scored at 10 Hz against the bodies the lidar actually hit
## (CLEAR MOT metrics): misses, false tracks, identity switches, and the
## position / velocity error of matched tracks.
var perc_gt := 0
var perc_fn := 0
var perc_fp := 0
var perc_idsw := 0
var perc_pos_sq := 0.0
var perc_vel_sq := 0.0
var perc_matches := 0
var perc_vel_matches := 0
## Comfort: lateral acceleration (v * yaw rate, low-passed) and its jerk,
## steering-wheel rate, and how often / how long the car stood still.
var lat_accel_max := 0.0
var lat_accel_rms := 0.0
var lat_jerk_max := 0.0
var lat_jerk_rms := 0.0
var steer_rate_max := 0.0
var time_stopped := 0.0
var stops := 0
## Stops with nothing that obliges one (no lead within 15 m, no pedestrian
## near the front, no red light ahead, no other car close by).
var unforced_stops := 0
## Stops made while the route's next step is a lane change.
var lane_change_stops := 0
## Slowest speed at the start of a lane change (INF: none made).
var lane_change_min_speed := INF
var lane_changes := 0
## Seconds with the car more than OFF_ROAD m from every lane.
var off_road_time := 0.0
## NPC-on-NPC crashes seen during the run (world events, not ego failures).
var npc_crashes := 0
var npc_crash_log: Array = []
var lane_dev_where := ""

var _ego: VehicleBody3D
var _network: TrafficNetwork
var _dev_sum := 0.0
var _dev_n := 0
var _jerk_sq := 0.0
var _jerk_n := 0
var _v_prev := NAN
var _a_filt := 0.0
var _a_prev := NAN
var _line_prev := {} # lane -> front offset last frame
var _last_hit := {} # body id -> time
var _half_length := 2.0
var _half_width := 0.95
var _braking_hard := false
var _loc_sum := 0.0
var _loc_n := 0
var _track_of := {} # truth body id -> track id last matched
var _truth_prev := {} # truth body id -> [position, time]
## Bodies the sensors hit recently: id -> [body, last time hit]. An object
## counts as visible for VISIBLE_FOR s after its last return, since a planar
## lidar with interleaved beams misses most things every other scan.
var _seen := {}
const VISIBLE_FOR := 0.5
var _frame := 0

var _lat_filt := 0.0
var _lat_prev := NAN
var _lat_sq := 0.0
var _latj_sq := 0.0
var _lat_n := 0
var _steer_prev := NAN
var _moving := false
var _was_blending := false
var _lead_gap := INF

const TTC_CRITICAL := 1.5
const OFF_ROAD := 2.5
const HARD_BRAKE := 4.0


func attach(ego: VehicleBody3D, network: TrafficNetwork) -> void:
	_ego = ego
	_network = network
	ego.collided.connect(_on_collided)
	network.crash.connect(_on_crash)


func _on_crash(a: Node3D, b: Node3D, closing: float) -> void:
	if b.is_in_group("ego"):
		return
	npc_crashes += 1
	if npc_crash_log.size() < 20:
		npc_crash_log.append({time = snappedf(time, 0.1), closing = snappedf(closing, 0.1),
				a = _crash_desc(a), b = _crash_desc(b), at = a.global_position.snapped(Vector3.ONE)})


static func _crash_desc(c: Node3D) -> String:
	return "%s v=%.1f lat=%.1f blocked=%s lc=%d%s" % [c.lane.name if c.lane else "-", c.speed, c._lateral.length(),
			c.blocked_by, c.lane_changes, " red" if c._running_red else ""]


func _on_collided(body: Node) -> void:
	if not body is CollisionObject3D:
		return
	if (body.collision_layer & (2 | 4 | 8 | 16)) == 0:
		return # road, ground, kerbs
	var id := body.get_instance_id()
	if time - _last_hit.get(id, -INF) > 2.0:
		collisions += 1
		var rel: Vector3 = _ego.global_transform.affine_inverse() * (body as Node3D).global_position
		collision_log.append({time = snappedf(time, 0.01), what = String(body.get_parent().name if body.name == "Body" else body.name),
				cls = Lidar.classify(body), speed = snappedf(_ego.speed(), 0.01),
				# where the other body was, in the car's frame (+z ahead, +x left)
				where = [snappedf(rel.x, 0.1), snappedf(rel.z, 0.1)],
				npc = _crash_desc(body.get_parent()) if body.get_parent() and "lane" in body.get_parent() else ""})
	_last_hit[id] = time


func _physics_process(delta: float) -> void:
	if _ego == null:
		return
	time += delta
	var v: float = _ego.speed()
	distance += absf(v) * delta
	if not is_nan(_v_prev):
		var a := (v - _v_prev) / delta
		# Low-pass the raw acceleration (contact jitter), then differentiate.
		_a_filt = lerpf(_a_filt, a, clampf(delta / 0.25, 0.0, 1.0))
		max_decel = maxf(max_decel, -_a_filt)
		if -_a_filt > HARD_BRAKE and not _braking_hard:
			hard_brakes += 1
		_braking_hard = -_a_filt > HARD_BRAKE * 0.75 if _braking_hard else -_a_filt > HARD_BRAKE
		# Jerk only while rolling: at a standstill the tyre contacts jitter.
		if not is_nan(_a_prev) and absf(v) > 0.5:
			var j := (_a_filt - _a_prev) / delta
			jerk_max = maxf(jerk_max, absf(j))
			_jerk_sq += j * j
			_jerk_n += 1
			jerk_rms = sqrt(_jerk_sq / _jerk_n)
		_a_prev = _a_filt
	_v_prev = v
	_comfort(v, delta)

	var ap: Autopilot = _ego.autopilot
	if ap.ekf and ap.ekf.initialized:
		var ep := ap.ekf.pos()
		var e := Vector2(ep.x - _ego.global_position.x, ep.z - _ego.global_position.z).length()
		loc_err_max = maxf(loc_err_max, e)
		_loc_sum += e
		_loc_n += 1
		loc_err_mean = _loc_sum / _loc_n
	_frame += 1
	for id in ap.perception.visible_truth:
		_seen[id] = [ap.perception.visible_truth[id], time]
	if _frame % 6 == 0 and not ap.perception.ground_truth_association:
		_score_perception(ap.perception)
	if ap.loc and ap.loc.has_route():
		# Ground truth: the real car against its reference path.
		var lane := ap.loc.lane()
		var p := _ego.global_position
		var off := lane.curve.get_closest_offset(lane.to_local(p))
		var q: Vector3 = _network.sample(lane, off)[0] + ap.loc.blend_at(off)
		var dev := Vector2(q.x - p.x, q.z - p.z).length()
		if dev > lane_dev_max:
			lane_dev_where = "%s/%s off %.0f v %.1f st %s blend %s t %.1f" % [lane.get_parent().name, lane.name, off, v,
					ap.behaviour.state_name(), ap.loc.blending(), time]
		lane_dev_max = maxf(lane_dev_max, dev)
		_dev_sum += dev
		_dev_n += 1
		lane_dev_mean = _dev_sum / _dev_n
		_check_signal(ap.loc.lane())
		var st := ap.behaviour.state_name()
		states[st] = states.get(st, 0.0) + delta
		_lead_gap = INF
		if ap.path:
			_check_lead(ap.path, v, delta)
		_check_stops(ap, v, delta)
	if _frame % 6 == 0:
		var near := _network.nearest(_ego.global_position, OFF_ROAD + 4.0)
		if near.is_empty() or near.distance > OFF_ROAD:
			off_road_time += 6.0 * delta
	_check_pedestrians()


func _comfort(v: float, delta: float) -> void:
	var st: float = _ego.steering
	if not is_nan(_steer_prev):
		steer_rate_max = maxf(steer_rate_max, absf(st - _steer_prev) / delta)
	_steer_prev = st
	if absf(v) < 0.5:
		_lat_prev = NAN
		return
	var lat := v * _ego.angular_velocity.y
	_lat_filt = lerpf(_lat_filt, lat, clampf(delta / 0.25, 0.0, 1.0))
	lat_accel_max = maxf(lat_accel_max, absf(_lat_filt))
	_lat_sq += _lat_filt * _lat_filt
	_lat_n += 1
	lat_accel_rms = sqrt(_lat_sq / _lat_n)
	if not is_nan(_lat_prev):
		var j := (_lat_filt - _lat_prev) / delta
		lat_jerk_max = maxf(lat_jerk_max, absf(j))
		_latj_sq += j * j
		lat_jerk_rms = sqrt(_latj_sq / _lat_n)
	_lat_prev = _lat_filt


func _check_stops(ap: Autopilot, v: float, delta: float) -> void:
	var blending := ap.loc.blending()
	if blending and not _was_blending:
		lane_changes += 1
		lane_change_min_speed = minf(lane_change_min_speed, absf(v))
	_was_blending = blending
	if ap.behaviour.state == Behaviour.State.ARRIVED:
		return
	if absf(v) < 0.3:
		time_stopped += delta
		if _moving:
			_moving = false
			stops += 1
			if ap.loc.next_step().get("kind", "") == "change":
				lane_change_stops += 1
			if not _stop_is_forced(ap):
				unforced_stops += 1
	elif absf(v) > 2.0:
		_moving = true


func _stop_is_forced(ap: Autopilot) -> bool:
	if _lead_gap < 15.0:
		return true
	var xf := _ego.global_transform
	for ped in get_tree().get_nodes_in_group("pedestrians"):
		var local: Vector3 = xf.affine_inverse() * (ped as Node3D).global_position
		if local.z > -2.0 and local.z < 14.0 and absf(local.x) < 5.0:
			return true
	for car in get_tree().get_nodes_in_group("cars"):
		if car.visible and (car as Node3D).global_position.distance_to(xf.origin) < 25.0:
			return true
	# A signal ahead that is not green (current lane or the next one).
	var lanes := [ap.loc.lane()]
	if not ap.loc.next_step().is_empty():
		lanes.append(ap.loc.next_step().lane)
	for lane: RoadLane in lanes:
		if lane.has_meta("signal"):
			var c: TrafficLightController = lane.get_meta("signal")
			if c.get_state(lane.get_meta("arm")) != TrafficLightController.Light.GREEN:
				return true
	return false


## Match confirmed tracks to the bodies the sensors hit this frame (Hungarian,
## 2.5 m gate, same class) and count misses, false tracks and ID switches.
func _score_perception(perc: Perception) -> void:
	var truth := []
	for id in _seen.keys():
		if time - _seen[id][1] > VISIBLE_FOR:
			_seen.erase(id)
			continue
		var body: Node3D = _seen[id][0] as Node3D
		if body == null or not is_instance_valid(body):
			continue
		var cls := Lidar.classify(body)
		if cls == "building":
			continue
		var p: Vector3 = perc.pose_correction * body.global_position
		# Velocity in the true world frame: EKF corrections move the
		# estimated frame, not the object.
		var w := body.global_position
		var v := Vector3.ZERO
		var prev: Array = _truth_prev.get(id, [])
		if not prev.is_empty() and time - prev[1] > 0.0 and time - prev[1] < 0.3:
			v = (w - prev[0]) / (time - prev[1])
			v.y = 0.0
		else:
			prev = []
		_truth_prev[id] = [w, time]
		truth.append({id = id, cls = cls, pos = p, vel = v, has_vel = not prev.is_empty()})
	var tracks: Array = perc.objects.values()
	var cost := []
	for t in truth:
		var row := PackedFloat64Array()
		row.resize(tracks.size())
		for j in tracks.size():
			var o: Dictionary = tracks[j]
			var d := Vector2(o.pos.x - t.pos.x, o.pos.z - t.pos.z).length()
			row[j] = d if o.cls == t.cls and d < 2.5 else 1e9
		cost.append(row)
	var assign := Hungarian.solve(cost, 1e9)
	var matched := {}
	perc_gt += truth.size()
	for i in truth.size():
		var t: Dictionary = truth[i]
		var j := assign[i]
		if j < 0:
			perc_fn += 1
			continue
		var o: Dictionary = tracks[j]
		matched[j] = true
		perc_pos_sq += pow(cost[i][j], 2)
		perc_matches += 1
		if t.has_vel:
			perc_vel_sq += (o.vel - t.vel).length_squared()
			perc_vel_matches += 1
		if _track_of.has(t.id) and _track_of[t.id] != o.id:
			perc_idsw += 1
		_track_of[t.id] = o.id
	for j in tracks.size():
		if not j in matched:
			# Only count tracks where the truth could have been (in range).
			var o: Dictionary = tracks[j]
			if o.pos.distance_to(perc.pose_correction * _ego.global_position) < 50.0:
				perc_fp += 1


## Time-to-collision and RSS against the nearest thing ahead on the planned
## path, from ground truth: NPC cars (their real speed) and static obstacles.
func _check_lead(path: RefPath, v: float, delta: float) -> void:
	var pos := _ego.global_position
	var fwd := _ego.global_basis.z
	var best := {}
	for car in get_tree().get_nodes_in_group("cars"):
		if not car.visible or car.lane == null:
			continue
		var heading: Vector3 = -car.global_basis.z
		var lead := _on_path(path, pos, fwd, car.global_position, car._half_length)
		if not lead.is_empty() and (best.is_empty() or lead.gap < best.gap):
			lead.v = car.speed * heading.dot(fwd)
			lead.same_way = heading.dot(fwd) > 0.7
			best = lead
	for body in get_tree().get_nodes_in_group("obstacles"):
		var half := 2.2 if body.is_in_group("vehicles") else 0.4
		var lead := _on_path(path, pos, fwd, body.global_position, half)
		if not lead.is_empty() and (best.is_empty() or lead.gap < best.gap):
			lead.v = 0.0
			lead.same_way = true
			best = lead
	if not best.is_empty():
		_lead_gap = best.gap
	if best.is_empty() or v < 0.5:
		return
	var t := Safety.ttc(best.gap, v, best.v)
	min_ttc = minf(min_ttc, t)
	if t < TTC_CRITICAL:
		ttc_critical_time += delta
	if best.same_way:
		var safe := Safety.rss_min_gap(v, best.v)
		if safe > 0.5:
			var ratio: float = best.gap / safe
			rss_min_ratio = minf(rss_min_ratio, ratio)
			if ratio < 1.0:
				rss_violation_time += delta


## {gap} if `p` sits on the path ahead (within a car width), else {}.
func _on_path(path: RefPath, pos: Vector3, fwd: Vector3, p: Vector3, half: float) -> Dictionary:
	var rel := p - pos
	rel.y = 0.0
	if rel.dot(fwd) < 0.0 or rel.length() > 80.0:
		return {}
	var pr := path.project(p, 0.0, rel.length() + 10.0)
	if pr.is_empty() or pr.lateral > 1.7:
		return {}
	return {gap = pr.s - _half_length - half}


## A violation is the front bumper crossing a stop line while it shows red.
func _check_signal(lane: RoadLane) -> void:
	if lane == null or not lane.has_meta("signal"):
		return
	var fwd := _ego.global_basis.z
	var front := _ego.global_position + fwd * _half_length
	var off := lane.curve.get_closest_offset(lane.to_local(front))
	var line: float = lane.get_meta("stop_offset") + _network.stop_margin
	var prev: float = _line_prev.get(lane, off)
	_line_prev[lane] = off
	if prev < line and off >= line:
		var controller: TrafficLightController = lane.get_meta("signal")
		if controller.get_state(lane.get_meta("arm")) == TrafficLightController.Light.RED:
			red_light_violations += 1


func _check_pedestrians() -> void:
	var xf := _ego.global_transform
	for ped in get_tree().get_nodes_in_group("pedestrians"):
		var p: Vector3 = ped.global_position
		if p.distance_squared_to(xf.origin) > 400.0:
			continue
		var local := xf.affine_inverse() * p
		var dx := maxf(absf(local.x) - _half_width, 0.0)
		var dz := maxf(absf(local.z) - _half_length, 0.0)
		var d := Vector2(dx, dz).length() - 0.3
		min_ped_distance = minf(min_ped_distance, maxf(d, 0.0))


func to_dict() -> Dictionary:
	var st := {}
	for k in states:
		st[k] = snappedf(states[k], 0.1)
	return {
		collisions = collisions,
		collision_log = collision_log,
		red_light_violations = red_light_violations,
		min_ped_distance = snappedf(min_ped_distance, 0.01) if min_ped_distance < INF else -1.0,
		lane_dev_mean = snappedf(lane_dev_mean, 0.001),
		lane_dev_max = snappedf(lane_dev_max, 0.001),
		jerk_rms = snappedf(jerk_rms, 0.01),
		jerk_max = snappedf(jerk_max, 0.01),
		max_decel = snappedf(max_decel, 0.01),
		distance = snappedf(distance, 0.1),
		state_time = st,
		min_ttc = snappedf(min_ttc, 0.01) if min_ttc < INF else -1.0,
		ttc_critical_time = snappedf(ttc_critical_time, 0.01),
		rss_violation_time = snappedf(rss_violation_time, 0.01),
		rss_min_ratio = snappedf(rss_min_ratio, 0.01) if rss_min_ratio < INF else -1.0,
		hard_brakes = hard_brakes,
		loc_err_mean = snappedf(loc_err_mean, 0.001),
		loc_err_max = snappedf(loc_err_max, 0.001),
		gnss_rejected = _ego.autopilot.ekf.rejected if _ego.autopilot.ekf else 0,
		mota = snappedf(1.0 - float(perc_fn + perc_fp + perc_idsw) / perc_gt, 0.001) if perc_gt > 0 else -1.0,
		perc_fn = perc_fn,
		perc_fp = perc_fp,
		perc_idsw = perc_idsw,
		perc_pos_rmse = snappedf(sqrt(perc_pos_sq / perc_matches), 0.001) if perc_matches > 0 else -1.0,
		perc_vel_rmse = snappedf(sqrt(perc_vel_sq / perc_vel_matches), 0.001) if perc_vel_matches > 0 else -1.0,
		lat_accel_max = snappedf(lat_accel_max, 0.01),
		lat_accel_rms = snappedf(lat_accel_rms, 0.01),
		lat_jerk_max = snappedf(lat_jerk_max, 0.01),
		lat_jerk_rms = snappedf(lat_jerk_rms, 0.01),
		steer_rate_max = snappedf(steer_rate_max, 0.01),
		time_stopped = snappedf(time_stopped, 0.1),
		stops = stops,
		unforced_stops = unforced_stops,
		lane_change_stops = lane_change_stops,
		lane_changes = lane_changes,
		lane_change_min_speed = snappedf(lane_change_min_speed, 0.01) if lane_change_min_speed < INF else -1.0,
		off_road_time = snappedf(off_road_time, 0.1),
		npc_crashes = npc_crashes,
		npc_crash_log = npc_crash_log,
		lane_dev_where = lane_dev_where,
	}
