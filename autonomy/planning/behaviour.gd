class_name Behaviour
extends RefCounted

## Behaviour layer: a finite state machine on top of a speed planner.
##
## Every frame it gathers "stop constraints" (a point on the path where the
## car must be going no faster than some speed): the speed limit and curves,
## red lights, yield and merge points, the goal, and anything the sensors
## see in the corridor ahead. The tightest constraint gives the target speed
## and decides the state:
##   CRUISE           nothing but the speed limit / curves
##   FOLLOW           adaptive cruise behind a moving vehicle
##   STOP_AT_LIGHT    red (or yellow we can stop for, or unseen) signal
##   YIELD            roundabout entry or merge with traffic in conflict
##   EMERGENCY_BRAKE  something in the way that needs a hard stop
##   LANE_CHANGE      blending into a neighbour lane
##   WAIT             stopped behind a static obstacle we can't get around yet
##   ARRIVED          goal reached
##
## Vehicles are predicted with Prediction (lane-following, lane-change and
## kinematic hypotheses), so a car drifting into our lane is followed before
## it is in it. A vehicle that has stood still for STALL_TIME with no light or
## queue to explain it is treated as broken down (an obstacle to pass).
## Car-sized things standing beside our lane hide whatever is behind them:
## in town the car slows to OCCLUSION_SPEED passing them, so that a pedestrian
## stepping out from behind can still be stopped for.

enum State { IDLE, CRUISE, FOLLOW, STOP_AT_LIGHT, YIELD, EMERGENCY_BRAKE, LANE_CHANGE, WAIT, ARRIVED }

const STATE_NAMES := ["IDLE", "CRUISE", "FOLLOW", "STOP_AT_LIGHT", "YIELD", "EMERGENCY_BRAKE", "LANE_CHANGE", "WAIT", "ARRIVED"]

# Vehicle and comfort parameters.
var half_length := 2.0
var half_width := 0.95
var corridor_margin := 0.55
var comfort_decel := 2.2
var yellow_max_decel := 4.0
var emergency_threshold := 3.5
var static_gap := 2.5
## How far short of a stop line to aim, m (covers the pose estimate's error).
var stop_line_margin := 1.0
## Room left behind a broken-down (or suspiciously stopped) vehicle, m.
var pass_gap := 6.0
var ped_gap := 4.0
var time_gap := 1.3
var min_gap := 3.0
## Fraction of the speed limit to aim for, leaving room for overshoot.
var limit_factor := 0.96
## Seconds of look-ahead for crossing pedestrians and vehicles.
var ped_horizon := 2.5
var vehicle_horizon := 1.5
## Speed (m/s) past the leading edge of a parked car or other occluder beside
## our lane, on roads up to OCCLUSION_MAX_LIMIT.
var occlusion_speed := 4.5
var occlusion_enabled := true
var kerb_speed := 6.0
const OCCLUSION_MAX_LIMIT := 16.7
const OCCLUSION_BAND := 2.6
## Pedestrians standing within this of our corridor get a slow pass, at kerb_speed.
const KERB_BAND := 4.5
const STALL_TIME := 5.0
## Hypotheses below this probability don't constrain the speed.
const MIN_HYP_PROB := 0.25

var state: int = State.IDLE
var reason := ""
## Last light reading, for the HUD: {state, distance} or {}.
var light := {}
## Object currently binding the speed, for the HUD/debug.
var lead := {}
var target_speed := 0.0
## Deceleration the binding constraint needs, m/s^2 (0 if none).
var required_decel := 0.0
var lane_change_request := "" # "", "route", "obstacle", "overtake"
## This frame's speed constraints and the curve/limit speed, for the learned policy.
var constraints: Array = []
var cruise_speed := 0.0
## Change lanes to pass vehicles slower than we want to go (race mode).
var overtake := false

var planner: RoutePlanner
var prediction: Prediction
var _upstream_cache := {}
## Seconds to keep yielding at a merge after the last conflict seen.
var _merge_hold := 0.0


func state_name() -> String:
	return STATE_NAMES[state]


## Decide the target speed. Returns nothing; read target_speed, state, etc.
func decide(pos: Vector3, fwd: Vector3, v: float, path: RefPath, objects: Dictionary,
		camera: TrafficLightCamera, loc: Localizer, dt: float) -> void:
	var cons := [] # {s, v_end, kind, label, obj}
	_merge_hold -= dt
	light = {}
	lead = {}
	lane_change_request = ""

	# 1. Speed limits and curves along the path.
	var cruise := INF
	for i in path.pts.size():
		var si := path.s[i]
		var vm := path.vmax[i] * limit_factor
		if si <= 0.0:
			if si > -1.5:
				cruise = minf(cruise, vm)
			continue
		cruise = minf(cruise, sqrt(vm * vm + 2.0 * comfort_decel * si))
	if cruise == INF:
		cruise = 5.0

	# 2. Map events: signals, yields, merges, goal, end of path.
	for ev in path.events:
		match ev.kind:
			"signal":
				if ev.s < -1.5:
					continue
				var obs := camera.observe(ev.lane)
				if light.is_empty():
					light = {state = obs.state, distance = ev.s, visible = obs.visible}
				if _must_stop_for_light(obs.state, ev.s, v):
					# A metre short of the line: room for the localization error.
					cons.append({s = ev.s - stop_line_margin, v_end = 0.0, kind = "light", label = "signal"})
			"yield":
				if ev.s > -0.5 and ev.s < 30.0 and _yield_conflict(ev, path, objects):
					cons.append({s = ev.s - 1.0, v_end = 0.0, kind = "yield", label = "roundabout"})
			"merge":
				# Yield before the taper. Past its start we are committed: no
				# stopping where the lanes overlap (we only react to what is
				# ahead of us, like any other traffic).
				if ev.s < 60.0 and ev.s > -0.5:
					if _merge_conflict(ev, path, objects, v, loc):
						_merge_hold = 2.0
					if _merge_hold > 0.0:
						cons.append({s = ev.s - 1.5, v_end = 0.0, kind = "yield", label = "merge"})
			"goal":
				cons.append({s = ev.s, v_end = 0.0, kind = "goal", label = "goal"})
			"end":
				cons.append({s = ev.s - 2.0, v_end = 0.0, kind = "end", label = ev.get("reason", "end")})

	# 3. Objects in or entering the corridor ahead.
	var corridor := half_width + corridor_margin
	var obstacle_ahead := {}
	for id in objects:
		var o: Dictionary = objects[id]
		if o.cls == "building":
			continue
		var hit := _closest_in_corridor(o, pos, fwd, path, corridor)
		var predicted := false
		var v_obj := 0.0
		if hit.is_empty() and o.cls == "pedestrian":
			hit = _predict_entry(o, path, corridor, v)
			predicted = not hit.is_empty()
		elif hit.is_empty() and o.cls == "vehicle":
			hit = _predict_vehicle(o, path, corridor, v) if prediction else _predict_entry(o, path, corridor, v)
			predicted = not hit.is_empty()
			v_obj = hit.get("v_along", 0.0)
		if hit.is_empty():
			continue
		var along: float = hit.s
		if o.cls == "vehicle" and not predicted:
			var d: Vector3 = path.dirs[hit.index]
			v_obj = maxf(o.vel.dot(d), 0.0)
			if v_obj < 0.5:
				v_obj = 0.0
		var cls: String = o.cls
		if cls == "vehicle" and not predicted and _stalled(o, along, path):
			o.stalled = true
			cls = "obstacle" # broken down: pass it like any obstacle
		var gap := min_gap
		match cls:
			"pedestrian":
				gap = ped_gap
			"obstacle":
				gap = static_gap
			_:
				gap = min_gap + time_gap * v_obj
		# Standing still with no light or queue to explain it: keep enough room
		# to pull out round it if it turns out to have broken down.
		if (o.get("stalled", false) or (cls == "vehicle" and not predicted and o.vel.length() < 1.0 \
				and o.age > 0.5 and _unexplained_stop(along, path))):
			gap = maxf(gap, pass_gap)
		var label: String = cls + (" (predicted)" if predicted else "")
		if o.get("stalled", false):
			label = "stalled vehicle"
		var c := {s = along - half_length - gap, v_end = v_obj, kind = cls,
				label = label, obj = o, dist = along - half_length}
		cons.append(c)
		if cls == "obstacle" and along < 60.0 and (obstacle_ahead.is_empty() or along < obstacle_ahead.dist):
			obstacle_ahead = c

	# 3b. Occlusions: car-sized things standing just beside our lane.
	var occ := _occlusion(objects, path, corridor, loc) if occlusion_enabled else {}
	if not occ.is_empty():
		cons.append(occ)
	# 3c. Someone standing at the kerb right beside our lane may step out.
	var kerb := _kerb_caution(objects, path, corridor, loc)
	if not kerb.is_empty():
		cons.append(kerb)

	constraints = cons
	cruise_speed = cruise
	# 4. Pick the binding constraint.
	target_speed = cruise
	var binding := {}
	for c in cons:
		var vt: float
		if c.s > 0.0:
			vt = sqrt(c.v_end * c.v_end + 2.0 * comfort_decel * c.s)
		else:
			# Inside the desired gap: fall back below the lead's speed.
			vt = c.v_end * clampf(1.0 + c.s / 8.0, 0.0, 1.0)
		if vt < target_speed:
			target_speed = vt
			binding = c
	required_decel = 0.0
	if not binding.is_empty() and v > binding.v_end:
		required_decel = (v * v - binding.v_end * binding.v_end) / (2.0 * maxf(binding.s, 0.25))

	# 5. Lane changes: around static obstacles, or because the route says so.
	if loc.blending():
		pass
	elif not obstacle_ahead.is_empty():
		lane_change_request = "obstacle"
	elif overtake and binding.get("kind", "") == "vehicle" and binding.dist < 60.0 \
			and binding.v_end < cruise - 3.0:
		lane_change_request = "overtake"
	elif loc.next_step().get("kind", "") == "change" and _change_deadline(loc) < maxf(45.0, v * 4.0):
		# Get into the lane the route needs, but not earlier than necessary.
		lane_change_request = "route"

	# 6. State.
	var reached_goal := false
	for ev in path.events:
		# At the goal, or held up right next to it by a stopped vehicle.
		if ev.kind == "goal" and (ev.s < 1.5 or (ev.s < 12.0 and binding.get("kind", "") == "vehicle" \
				and binding.v_end < 0.5)):
			reached_goal = true
	if reached_goal and v < 0.6:
		state = State.ARRIVED
		reason = "goal reached"
		target_speed = 0.0
		return
	lead = binding.get("obj", {})
	if not binding.is_empty() and binding.kind in ["pedestrian", "obstacle", "vehicle"] \
			and required_decel > emergency_threshold and v > 1.0:
		state = State.EMERGENCY_BRAKE
	elif loc.blending():
		state = State.LANE_CHANGE
	elif binding.is_empty():
		state = State.CRUISE
	else:
		match binding.kind:
			"light":
				state = State.STOP_AT_LIGHT
			"yield":
				state = State.YIELD
			"vehicle":
				state = State.FOLLOW
			"pedestrian":
				state = State.EMERGENCY_BRAKE if required_decel > comfort_decel else State.WAIT
			"obstacle", "end":
				state = State.WAIT if v < 3.0 else State.CRUISE
			"occlusion":
				state = State.CRUISE
			_:
				state = State.CRUISE
	reason = binding.get("label", "speed limit")


## Meters left to make the route's next lane change: to the end of this lane,
## or, when the lane we change into holds the goal, to a little before it.
func _change_deadline(loc: Localizer) -> float:
	var end := loc.network.lane_length(loc.lane())
	if loc.idx + 2 == loc.route.size():
		end = minf(end, loc.goal_offset - 25.0)
	return end - loc.offset


func _must_stop_for_light(light_state: int, d: float, v: float) -> bool:
	match light_state:
		TrafficLightController.Light.GREEN:
			return false
		TrafficLightController.Light.RED:
			return true
		_: # yellow or unseen: stop if we comfortably can
			if d <= 0.0:
				return light_state != TrafficLightController.Light.YELLOW
			return v * v / (2.0 * d) <= yellow_max_decel


## Nearest return of `o` inside the corridor ahead: {s, index, lateral} or {}.
func _closest_in_corridor(o: Dictionary, pos: Vector3, fwd: Vector3, path: RefPath, corridor: float) -> Dictionary:
	var best := {}
	for p in o.points:
		var rel: Vector3 = p - pos
		rel.y = 0.0
		var r := rel.length()
		if rel.dot(fwd) < 0.0 or r > path.length + 2.0:
			continue
		# A point within `corridor` of path point i is at least r - corridor
		# along the path, so skip everything before that.
		var pr := path.project(p, r - corridor - 2.0, r * 1.6 + 6.0)
		if pr.is_empty() or pr.lateral > corridor:
			continue
		if best.is_empty() or pr.s < best.s:
			best = pr
	return best


## A vehicle standing still for STALL_TIME `along` m ahead with no reason to:
## no signal, yield or merge point between us and just past it.
func _stalled(o: Dictionary, along: float, path: RefPath) -> bool:
	if o.get("stalled", false):
		return true
	if o.get("still_time", 0.0) < STALL_TIME:
		return false
	return _unexplained_stop(along, path)


## No signal, yield or merge point between us and a little past `along`:
## nothing that would make a car stand there in a queue.
func _unexplained_stop(along: float, path: RefPath) -> bool:
	for ev in path.events:
		if ev.kind in ["signal", "yield", "merge"] and ev.s > -1.0 and ev.s < along + 40.0:
			return false
	return true


## The first time a likely predicted trajectory of `o` comes within our
## corridor (widened by its half width and uncertainty) at a place and time
## we could meet it: {s, index, lateral, v_along (its speed along our path
## there)} or {}.
func _predict_vehicle(o: Dictionary, path: RefPath, corridor: float, ego_v: float) -> Dictionary:
	if o.age < 0.2 or o.vel.length() < 1.0:
		return {}
	# Traffic behind us is its business, not ours (it sees us).
	var now := path.project(o.pos)
	if now.is_empty() or now.s < -half_length - 1.0:
		return {}
	if now.s < 1.0 and now.lateral < corridor + 1.0:
		return {}
	var best := {}
	for h in prediction.of(o.id):
		if h.prob < MIN_HYP_PROB:
			continue
		var pts: PackedVector3Array = h.pts
		for k in range(1, pts.size()):
			var t := k * Prediction.DT
			var pr := path.project(pts[k])
			if pr.is_empty() or pr.s < 0.5 or pr.s > path.length - 1.0:
				continue # behind us or past the path: projections there are meaningless
			if pr.lateral > corridor + 0.95 + 0.5 * h.sigma[k]:
				continue
			# Where we'll be by then, roughly: only a conflict if we could meet.
			if pr.s > ego_v * (t + 1.5) + 8.0:
				break
			var d: Vector3 = path.dirs[pr.index]
			var v_along := maxf((pts[mini(k + 1, pts.size() - 1)] - pts[k - 1]).dot(d) / (2.0 * Prediction.DT), 0.0)
			if v_along > ego_v + 1.0 and pr.s > ego_v * t:
				break # it gets there ahead of us and pulls away
			var hit := {s = pr.s, index = pr.index, lateral = pr.lateral, v_along = v_along if v_along > 3.0 else 0.0}
			# Keep the most restrictive (nearest) entry.
			if best.is_empty() or hit.s < best.s:
				best = hit
			break
	return best


## Slow-down constraint for the nearest occluder beside our lane ahead, or {}.
func _occlusion(objects: Dictionary, path: RefPath, corridor: float, loc: Localizer) -> Dictionary:
	if loc.network.speed_limit(loc.lane()) > OCCLUSION_MAX_LIMIT:
		return {}
	var best := {}
	for id in objects:
		var o: Dictionary = objects[id]
		if not (o.cls == "obstacle" or (o.cls == "vehicle" and o.vel.length() < 0.5)):
			continue
		# Seen from behind, a parked car shows only its 1.9 m rear: anything
		# wider than a cone or post can hide someone.
		if o.points.size() < 3 or _extent(o.points) < 1.5:
			continue
		var s_min := INF
		var lat_min := INF
		for p in o.points:
			var pr := path.project(p, 0.0, 45.0)
			if pr.is_empty():
				continue
			s_min = minf(s_min, pr.s)
			lat_min = minf(lat_min, pr.lateral)
		if s_min == INF or lat_min < corridor or lat_min > corridor + OCCLUSION_BAND or s_min < 1.0:
			continue
		var c := {s = s_min - half_length - 0.5, v_end = occlusion_speed, kind = "occlusion",
				label = "occluded area", obj = o, dist = s_min - half_length}
		if best.is_empty() or c.s < best.s:
			best = c
	return best


## Slow-down for the nearest pedestrian standing (or dawdling) within
## KERB_BAND of our corridor ahead, in town: or {}.
func _kerb_caution(objects: Dictionary, path: RefPath, corridor: float, loc: Localizer) -> Dictionary:
	if loc.network.speed_limit(loc.lane()) > OCCLUSION_MAX_LIMIT:
		return {}
	var best := {}
	for id in objects:
		var o: Dictionary = objects[id]
		if o.cls != "pedestrian" or o.vel.length() > 0.6:
			continue
		var pr := path.project(o.pos, 0.0, 50.0)
		if pr.is_empty() or pr.s < 2.0 or pr.lateral < corridor or pr.lateral > corridor + KERB_BAND:
			continue
		var c := {s = pr.s - half_length - 1.0, v_end = kerb_speed, kind = "occlusion",
				label = "pedestrian at the kerb", obj = o, dist = pr.s - half_length}
		if best.is_empty() or c.s < best.s:
			best = c
	return best


static func _extent(pts: Array) -> float:
	var lo := Vector2(INF, INF)
	var hi := Vector2(-INF, -INF)
	for p in pts:
		lo = Vector2(minf(lo.x, p.x), minf(lo.y, p.z))
		hi = Vector2(maxf(hi.x, p.x), maxf(hi.y, p.z))
	return (hi - lo).length()


## Frenet-frame prediction for something moving across the path.
func _predict_entry(o: Dictionary, path: RefPath, corridor: float, ego_v: float) -> Dictionary:
	var speed: float = o.vel.length()
	var ped: bool = o.cls == "pedestrian"
	if speed < (0.4 if ped else 1.0) or o.age < 0.15:
		return {}
	var pr := path.project(o.pos, 0.0, path.length)
	if pr.is_empty() or pr.lateral > 14.0:
		return {}
	var i: int = pr.index
	var dir: Vector3 = path.dirs[i]
	# Must sit beside the path, not off its start (e.g. right behind us).
	var off_path: Vector3 = o.pos - path.pts[i]
	off_path.y = 0.0
	if absf(off_path.dot(dir)) > 2.0:
		return {}
	var normal := dir.cross(Vector3.UP)
	var d0: float = (o.pos - path.pts[i]).dot(normal)
	var vd: float = o.vel.dot(normal)
	var vs: float = o.vel.dot(dir)
	# Only things closing in on the path sideways.
	if absf(vd) < (0.4 if ped else 1.0) or signf(vd) == signf(d0):
		return {}
	var horizon := ped_horizon if ped else vehicle_horizon
	var margin := 0.3 if ped else 0.0
	var t := 0.0
	while t <= horizon:
		var d := d0 + vd * t
		if absf(d) < corridor + margin:
			var s_at: float = pr.s + vs * t
			# Irrelevant if we'll be long past (or not there yet for far things).
			if s_at < 0.0:
				return {}
			if ped or s_at < ego_v * (t + 1.5) + 8.0:
				return {s = s_at, index = clampi(i + int(vs * t), 0, path.pts.size() - 1), lateral = absf(d)}
			return {}
		t += 0.25
	return {}


## Any vehicle in, or about to be in, the first stretch of our path through the roundabout?
func _yield_conflict(ev: Dictionary, path: RefPath, objects: Dictionary) -> bool:
	var centre: Vector3 = ev.junction.global_position
	for id in objects:
		var o: Dictionary = objects[id]
		if o.cls != "vehicle" or o.pos.distance_to(centre) > 34.0:
			continue
		# Our own leader still on the approach lane isn't a conflict.
		var own := path.project(o.pos, -6.0, ev.s - 0.5)
		if not own.is_empty() and own.lateral < 2.0:
			continue
		var t := 0.0
		while t <= 3.0:
			var q: Vector3 = o.pos + o.vel * t
			var pr := path.project(q, ev.s - 2.0, ev.s + 22.0)
			if not pr.is_empty() and pr.lateral < 3.2:
				return true
			t += 0.5
	return false


## Gap acceptance at a merge: is someone on a feeding lane going to reach the
## merge point within a couple of seconds of us?
func _merge_conflict(ev: Dictionary, path: RefPath, objects: Dictionary, v: float, loc: Localizer) -> bool:
	var net := loc.network
	var overlap: float = ev.get("overlap", 0.0)
	var ours_to_end: float = ev.s + overlap
	var inside: bool = ev.s <= -0.5
	# Time for us to get all the way through the merge, speeding up at 2 m/s^2.
	var t_e := (-v + sqrt(v * v + 4.0 * maxf(ours_to_end, 0.0))) / 2.0
	var key: RoadLane = ev.into
	if not key in _upstream_cache:
		_upstream_cache[key] = _upstream(net, ev.others, 160.0)
	var feeders: Array = _upstream_cache[key]
	for id in objects:
		var o: Dictionary = objects[id]
		if o.cls != "vehicle":
			continue
		for f in feeders:
			var lane: RoadLane = f.lane
			var off := lane.curve.get_closest_offset(lane.to_local(o.pos))
			var sp: Array = net.sample(lane, off)
			if sp[0].distance_to(o.pos) > 2.6:
				continue
			var theirs_to_end: float = net.lane_length(lane) - off + f.extra
			var v_o: float = maxf(o.vel.dot(sp[1]), 0.0)
			var behind := theirs_to_end > ours_to_end + 1.0
			# A car stopped behind us (usually waiting for us) is no conflict:
			# whoever is ahead goes first, which breaks the standoff. Once we
			# are in the taper we are committed and only yield to cars ahead.
			if behind and (v_o < 1.0 or inside):
				break
			if absf(theirs_to_end - ours_to_end) < 8.0:
				return true # alongside
			var t_o := theirs_to_end / maxf(v_o, 0.5)
			# Conflict unless it clears the merge well before us, or reaches
			# it well after we are through: we join slower than the traffic,
			# so a fast car needs a long gap to slow down behind us.
			var slack := 2.0 + clampf(v_o - v, 0.0, 20.0) * 0.25
			if t_o > t_e - 1.5 and t_o < t_e + slack:
				return true
			break
	return false


func _upstream(net: TrafficNetwork, lanes: Array, reach: float) -> Array:
	var out := []
	var frontier := []
	for l in lanes:
		frontier.append({lane = l, extra = 0.0})
	var seen := {}
	while not frontier.is_empty():
		var f: Dictionary = frontier.pop_back()
		if f.lane in seen:
			continue
		seen[f.lane] = true
		out.append(f)
		var extra: float = f.extra + net.lane_length(f.lane)
		if extra > reach:
			continue
		for lane in planner.predecessors(f.lane):
			frontier.append({lane = lane, extra = extra})
	return out
