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
## The longitudinal controller is the ACC model (Kesting, Treiber & Helbing
## 2010: the Improved IDM blended with the constant-acceleration heuristic),
## run against every constraint: smooth by construction, comfortable when it
## can be, as hard as it must be when a gap closes fast.
var acc_a := 2.0 # comfortable acceleration, m/s^2
var acc_b := 2.0 # comfortable deceleration, m/s^2
const ACC_DELTA := 4.0
const ACC_COOLNESS := 0.99
const B_MAX := 9.0
## Deceleration used to slow ahead of curves and lower limits, m/s^2.
var approach_decel := 1.3
## Acceleration the speed planner asks for this frame (rules policy), m/s^2.
var accel_cmd := 0.0
## Extra deceleration to drop in behind a car at a merge (INF: none).
var merge_slot_accel := INF
## Vehicles the merge logic is handling this frame (no crossing prediction for them).
var _merge_ids := {}
## A merge is coming up (or under way) this frame.
var merging := false
## MOBIL's safe deceleration for the car we merge in front of, m/s^2.
const MERGE_SAFE_DECEL := 3.0
## The constraint the ACC acceleration came from ({} = free road).
var acc_binding := {}
var yellow_max_decel := 4.0
var emergency_threshold := 3.5
var static_gap := 2.5
## How far short of a stop line to aim, m (covers the pose estimate's error).
var stop_line_margin := 1.0
## Room left behind a broken-down (or suspiciously stopped) vehicle, m.
var pass_gap := 8.0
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
const STALL_TIME := 3.5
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
	merge_slot_accel = INF
	_merge_ids.clear()
	merging = false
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
		cruise = minf(cruise, sqrt(vm * vm + 2.0 * approach_decel * si))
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
					cons.append({s = ev.s - stop_line_margin, v_end = 0.0, kind = "light", label = "signal", s0 = 0.5, T = 0.8})
			"yield":
				if ev.s > -0.5 and ev.s < 30.0 and _yield_conflict(ev, path, objects):
					cons.append({s = ev.s - 1.0, v_end = 0.0, kind = "yield", label = "roundabout", s0 = 0.5, T = 0.6})
			"merge":
				# Zip in like a driver on an acceleration lane: every car on
				# the lanes we merge with is projected onto our path by its
				# distance to the join. The ones that get there first are
				# virtual leaders (follow them in); one too close beside or
				# behind is let past. Stopping is the last resort, at the end
				# of our lane.
				var to_join: float = ev.s + ev.get("overlap", 0.0)
				if to_join > -1.0 and to_join < 180.0:
					merging = true
					_merge_virtual(ev, objects, v, loc, cons)
			"goal":
				cons.append({s = ev.s, v_end = 0.0, kind = "goal", label = "goal", s0 = 0.5, T = 0.6})
			"end":
				# The end of the lane before a lane change the route needs: only
				# a wall once we are close enough to have to stop for it (the
				# change is meant to happen long before, at speed).
				if ev.get("reason", "") != "lane change" or ev.s < v * v / (2.0 * acc_b) + maxf(25.0, 2.0 * v):
					cons.append({s = ev.s - 2.0, v_end = 0.0, kind = "end", label = ev.get("reason", "end"), s0 = 0.5, T = 0.6})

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
		elif hit.is_empty() and o.cls == "vehicle" and not id in _merge_ids:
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
		var s0 := min_gap
		var T := time_gap
		match cls:
			"pedestrian":
				gap = ped_gap
				s0 = ped_gap
				T = 0.5
			"obstacle":
				gap = static_gap
				s0 = static_gap
				T = 0.5
			_:
				gap = min_gap + time_gap * v_obj
		# Standing still with no light or queue to explain it: keep enough room
		# to pull out round it if it turns out to have broken down.
		if (o.get("stalled", false) or (cls == "vehicle" and not predicted and o.vel.length() < 1.0 \
				and o.age > 0.5 and _unexplained_stop(along, path))):
			gap = maxf(gap, pass_gap)
			s0 = maxf(s0, pass_gap)
		# Already pulling out round it: creep past (it leaves the corridor
		# as we move over) instead of holding the waiting distance.
		if loc.blending() and (cls == "obstacle" or o.get("stalled", false)):
			gap = 1.0
			s0 = 1.0
			T = 0.0
		var label: String = cls + (" (predicted)" if predicted else "")
		if o.get("stalled", false):
			label = "stalled vehicle"
		var c := {s = along - half_length - gap, v_end = v_obj, kind = cls,
				label = label, obj = o, dist = along - half_length, s0 = s0, T = T}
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
	_plan_accel(v, cruise, cons, path)

	# 5. Lane changes: around static obstacles, or because the route says so.
	if loc.blending():
		pass
	elif not obstacle_ahead.is_empty():
		lane_change_request = "obstacle"
	elif overtake and binding.get("kind", "") == "vehicle" and binding.dist < 60.0 \
			and binding.v_end < cruise - 3.0:
		lane_change_request = "overtake"
	elif loc.next_step().get("kind", "") == "change" and _change_deadline(loc) < _change_window(loc, v):
		# Get into the lane the route needs in good time, at speed, like a
		# driver who reads the signs: take the first safe gap in the window.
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
	# The state follows whatever actually sets the acceleration.
	binding = acc_binding
	lead = binding.get("obj", {})
	if not binding.is_empty() and binding.kind in ["pedestrian", "obstacle", "vehicle"] \
			and accel_cmd < -emergency_threshold and v > 1.0:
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
				state = State.EMERGENCY_BRAKE if accel_cmd < -comfort_decel * 1.5 else State.WAIT
			"obstacle", "end":
				state = State.WAIT if v < 3.0 else State.CRUISE
			"occlusion":
				state = State.CRUISE
			_:
				state = State.CRUISE
	reason = binding.get("label", "speed limit")


## ACC acceleration over every constraint. Slow zones (occlusions, kerbs)
## lower the desired speed ahead of them; everything else is a leader: a car
## (moving at v_end) or a standing one (a stop line, a pedestrian, the goal)
## at bumper gap g with standstill gap s0 and time gap T.
func _plan_accel(v: float, cruise: float, cons: Array, path: RefPath = null) -> void:
	var v0 := cruise
	# Slower zones ahead (curves, lower limits, occlusions, kerbs) must be
	# reached at their speed: the deceleration that does exactly that, once
	# it exceeds approach_decel (so braking starts at a steady, gentle rate).
	var a_zone := INF
	for c in cons:
		if c.kind == "occlusion":
			v0 = minf(v0, sqrt(c.v_end * c.v_end + 2.0 * approach_decel * maxf(c.s, 0.0)))
			if v > c.v_end:
				a_zone = minf(a_zone, (c.v_end * c.v_end - v * v) / (2.0 * maxf(c.s, 0.5)))
	if path:
		for i in path.pts.size():
			var si := path.s[i]
			var vm := path.vmax[i] * limit_factor
			if si > 0.5 and v > vm:
				a_zone = minf(a_zone, (vm * vm - v * v) / (2.0 * si))
	v0 = maxf(v0, 0.1)
	# Joining fast traffic from a ramp: use the car's performance.
	var a_comfort := acc_a
	if merging:
		acc_a = maxf(acc_a, 2.8)
	var a := free_accel(v, v0)
	acc_binding = {}
	for c in cons:
		if c.kind == "occlusion":
			if c.s < 30.0 and v0 < cruise - 0.5 and acc_binding.is_empty():
				acc_binding = c
			continue
		var s0: float = c.get("s0", 0.5)
		# Gap to whatever we must not reach: the bumper gap for objects, the
		# stop point plus the standstill gap for map events.
		var g: float = c.dist if c.has("dist") else c.s + s0
		var ac := acc(v, v0, g, c.v_end, s0, c.get("T", 0.6))
		if ac < a:
			a = ac
			acc_binding = c
	if a_zone < -approach_decel * 0.9:
		a = minf(a, a_zone)
	accel_cmd = minf(a, merge_slot_accel)
	acc_a = a_comfort


## IIDM free-road term towards v0.
func free_accel(v: float, v0: float) -> float:
	if v <= v0:
		return acc_a * (1.0 - pow(v / v0, ACC_DELTA))
	return -acc_b * (1.0 - pow(v0 / v, acc_a * ACC_DELTA / acc_b))


## ACC model acceleration behind a leader at gap `g` moving at `v_l`.
func acc(v: float, v0: float, g: float, v_l: float, s0: float, T: float) -> float:
	g = maxf(g, 0.05)
	var dv := v - v_l
	var s_star := s0 + maxf(0.0, v * T + v * dv / (2.0 * sqrt(acc_a * acc_b)))
	var z := s_star / g
	var a_free := free_accel(v, v0)
	var a_iidm: float
	if v <= v0:
		if z >= 1.0:
			a_iidm = acc_a * (1.0 - z * z)
		else:
			a_iidm = a_free * (1.0 - pow(z, 2.0 * acc_a / maxf(a_free, 0.01))) if a_free > 0.0 else a_free
	else:
		a_iidm = a_free + acc_a * (1.0 - z * z) if z >= 1.0 else a_free
	# Bounded by what the brakes can do (Treiber & Kesting use b_max = 9):
	# otherwise a car appearing right beside us (a predicted cut-in at
	# almost zero gap) blows the (s*/s)^2 term up to thousands of m/s^2 and
	# the blend below can't cool it down.
	a_iidm = maxf(a_iidm, -B_MAX)	# Constant-acceleration heuristic (leader assumed to keep its speed):
	# the deceleration that just avoids reaching it, with a metre spare; for
	# something standing still, the whole standstill gap (so we stop where
	# we meant to, e.g. far enough back to pull out round it).
	var a_cah := 0.0
	if dv > 0.0:
		var spare := s0 if v_l < 0.5 else 1.0
		a_cah = -dv * dv / (2.0 * maxf(g - spare, 0.05))
	if a_iidm >= a_cah:
		return a_iidm
	return (1.0 - ACC_COOLNESS) * a_iidm + ACC_COOLNESS * (a_cah + acc_b * tanh((a_iidm - a_cah) / acc_b))


## How early a route lane change is attempted (distance to the deadline), m.
func _change_window(loc: Localizer, v: float) -> float:
	var fast := loc.network.speed_limit(loc.lane()) > 20.0
	return maxf(160.0 if fast else 70.0, v * 8.0)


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
			# By then we are long past that point (with margin for slowing
			# a little): it crosses behind us, no conflict.
			if pr.s + 2.0 * half_length < ego_v * t * 0.8:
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
		# A queue (cars waiting at a light or junction ahead) is traffic, not
		# a parked car hiding the pavement: only long-standing, unexplained
		# stops count.
		if o.cls == "vehicle" and (o.get("still_time", 0.0) < 3.0 or not _unexplained_stop(s_min, path)):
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


## Virtual leaders for a merge (see decide): appends constraints to `cons`
## and sets merge_slot_accel when a car beside or just behind must go first.
func _merge_virtual(ev: Dictionary, objects: Dictionary, v: float, loc: Localizer, cons: Array) -> void:
	var net := loc.network
	var ours: float = ev.s + ev.get("overlap", 0.0) # to the join point
	var key: RoadLane = ev.into
	if not key in _upstream_cache:
		_upstream_cache[key] = _upstream(net, ev.others, 200.0)
	var feeders: Array = _upstream_cache[key]
	var must_yield := {}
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
			var theirs: float = net.lane_length(lane) - off + f.extra
			var v_o: float = maxf(o.vel.dot(sp[1]), 0.0)
			_merge_ids[id] = true
			var lead_by := ours - theirs # > 0: it reaches the join first
			var length := 2.0 * half_length + 0.5
			if lead_by > length:
				# Ahead of us in merge order: follow it in.
				cons.append({s = lead_by - length - min_gap - time_gap * v_o, v_end = v_o, kind = "vehicle",
						label = "merge gap", obj = o, dist = lead_by - length, s0 = min_gap, T = time_gap})
			else:
				# Beside or behind us: fine if it keeps a second's gap behind
				# us without braking hard for it; otherwise let it go first.
				var gap := -lead_by - length
				var ok := gap > 0.0 and gap > v_o * 0.6 \
						and (v_o <= v or (v_o - v) * (v_o - v) / (2.0 * maxf(gap - 2.0, 0.5)) < MERGE_SAFE_DECEL)
				# A faster car that reaches the join well before us is simply
				# in front by then: no conflict to resolve.
				var t_us := ours / maxf(v, 3.0)
				var t_them := theirs / maxf(v_o, 1.0)
				if not ok and t_them < t_us - 1.5:
					ok = true
				if not ok and (must_yield.is_empty() or theirs < must_yield.theirs):
					must_yield = {v = v_o, theirs = theirs, obj = o}
			break
	if must_yield.is_empty():
		return
	# Drop back behind it, gently; and if the lane is running out, stop at its end.
	if must_yield.v > v + 2.0:
		# Faster: it passes us anyway. Never slow down for it (slowing on an
		# acceleration lane is how merges go wrong): keep building speed to
		# match the traffic, and drop in behind once we're up to pace.
		if v > 0.8 * must_yield.v:
			merge_slot_accel = -1.0
	else:
		var slot: float = 0.7 * ((must_yield.v - 3.0) - v)
		merge_slot_accel = maxf(slot, -2.5) if slot < 0.0 else INF
	# Last resort, for a car beside us at our pace that won't let us in:
	# wait at the start of the taper, where the lanes are still apart. Never
	# stop inside it (that is standing in the other lane), and never for a
	# faster car (it passes; stopping for it is how merges go wrong).
	if must_yield.v <= v + 2.0 and ev.s > 0.0 and ev.s < v * v / (2.0 * 1.5) + 20.0:
		cons.append({s = ev.s - 1.5, v_end = 0.0, kind = "yield", label = "merge", s0 = 0.5, T = 0.6,
				obj = must_yield.obj})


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
