class_name FrenetPlanner
extends RefCounted

## Lateral planning in the Frenet frame of the reference path, the "path" half
## of a path-speed decomposition (Behaviour plans the speed along it).
##
## Candidates are quintic lateral profiles d(s) (Werling et al. 2010) from the
## car's current lateral state (offset d0 and slope d0') to an end offset d_T,
## reached after s_T meters and held from there:
##   d_T: the lane centre, nudges either side within the lane, and the centre
##        of each neighbour lane running the same way (a lane change);
##   s_T: a few transition lengths, scaled with speed.
## Every candidate is swept against the tracked world: static things by their
## lidar returns, moving things along their predicted trajectories (each
## hypothesis inflated by its uncertainty) at the time the car would get
## there. Re-planning starts from where the previous plan says the car should
## be now ("stitching"), not from where it measurably is: pure pursuit cuts
## curves a little, and starting from the measured offset would bake that
## error into every new plan and let it grow. Only a large deviation resets
## the start to the measurement.
## Vehicles driving ahead of us in our own lane are left to the speed
## planner (following them is not a reason to swerve). The cost adds:
##   blocked path (how much of the path is unusable before a collision),
##   clearance, lateral offset, lateral jerk (integral of d''^2), lane change,
##   and change from the previous plan (hysteresis).
## The planner re-plans at PLAN_HZ and keeps the chosen profile anchored to
## the distance driven in between.

const PLAN_HZ := 10.0
const NUDGES := [0.0, 0.35, -0.35, 0.7, -0.7]
## Transition lengths as seconds of travel; s_T = max(v * t, MIN_LENGTH).
const LENGTHS := [1.6, 2.6, 3.8]
const MIN_LENGTH := 10.0
const CHECK_STEP := 2.0
const REACH := 70.0
## Ego footprint: three circles along the car.
const RADIUS := 1.05
const CIRCLES := [-1.4, 0.0, 1.4]
const MARGIN := 0.3
## Re-plan from the measured offset only if it is this far off the plan.
const RESYNC := 1.0

var w_offset := 1.0
var w_jerk := 400.0
var w_clear := 2.0
var w_change := 6.0
var w_prev := 1.5
var w_block := 0.6

## The plan in force: {d0, d0p, d_end, s_end, at (odometer when planned),
## change: "" / "left" / "right", cost}.
var chosen := {}
## Last evaluated candidates, for the debug view: [{pts, cost, ok, chosen}].
var candidates: Array = []

var _timer := 0.0


## Lateral offsets (m, + = left) for every point of `path`; also decides
## whether a lane change would get us past something (`chosen.change`).
## `odometer` is the distance driven so far.
func plan(path: RefPath, loc: Localizer, objects: Dictionary, prediction: Prediction,
		pos: Vector3, fwd: Vector3, v: float, odometer: float, dt: float, net: TrafficNetwork,
		can_change: bool) -> PackedFloat32Array:
	_timer -= dt
	if loc.blending() or path.pts.size() < 3:
		# The localizer's lane-change blend owns the lateral motion right now.
		chosen = {}
		_timer = 0.0
		return _flat(path)
	if _timer <= 0.0 or chosen.is_empty():
		_timer = 1.0 / PLAN_HZ
		_replan(path, loc, objects, prediction, pos, fwd, v, odometer, net, can_change)
	return _profile(path, odometer)


func _flat(path: RefPath) -> PackedFloat32Array:
	var out := PackedFloat32Array()
	out.resize(path.pts.size())
	return out


## d at path distance s for a plan.
static func quintic(d0: float, d0p: float, d_end: float, s_end: float, s: float) -> float:
	if s <= 0.0:
		return d0 + d0p * s
	if s >= s_end:
		return d_end
	# d(0) = d0, d'(0) = d0p, d''(0) = 0, d(S) = d_end, d'(S) = d''(S) = 0
	var S := s_end
	var a3 := (10.0 * (d_end - d0) - 6.0 * d0p * S) / pow(S, 3)
	var a4 := (-15.0 * (d_end - d0) + 8.0 * d0p * S) / pow(S, 4)
	var a5 := (6.0 * (d_end - d0) - 3.0 * d0p * S) / pow(S, 5)
	return d0 + d0p * s + a3 * pow(s, 3) + a4 * pow(s, 4) + a5 * pow(s, 5)


func _profile(path: RefPath, odometer: float) -> PackedFloat32Array:
	var out := _flat(path)
	if chosen.is_empty():
		return out
	var moved: float = odometer - chosen.at
	for i in path.pts.size():
		out[i] = quintic(chosen.d0, chosen.d0p, chosen.d_end, chosen.s_end, path.s[i] + moved)
	return out


static func left_of(dir: Vector3) -> Vector3:
	return Vector3(dir.z, 0.0, -dir.x)


func _replan(path: RefPath, loc: Localizer, objects: Dictionary, prediction: Prediction,
		pos: Vector3, fwd: Vector3, v: float, odometer: float, net: TrafficNetwork, can_change: bool) -> void:
	# Current lateral state relative to the (un-nudged) reference path.
	var i0 := path.nearest_index(pos)
	var dir: Vector3 = path.dirs[i0]
	var left := left_of(dir)
	var d_meas := (pos - path.pts[i0]).dot(left)
	var d0 := 0.0
	var d0p := 0.0
	if not chosen.is_empty() and chosen.change == "":
		var moved: float = odometer - chosen.at
		d0 = quintic(chosen.d0, chosen.d0p, chosen.d_end, chosen.s_end, moved)
		d0p = (quintic(chosen.d0, chosen.d0p, chosen.d_end, chosen.s_end, moved + 0.5) - d0) / 0.5
	if absf(d_meas - d0) > RESYNC:
		d0 = d_meas
		d0p = clampf(fwd.dot(left) / maxf(fwd.dot(dir), 0.2), -0.5, 0.5)
	# End offsets: nudges (not inside junctions, roundabouts or merge
	# tapers: lanes overlap there), plus neighbour lane centres.
	var ends := []
	var lane_here := loc.lane()
	var tight := lane_here.has_meta("turn") or net._junction_of(lane_here) != null or net.merges_at_end(lane_here)
	# At speed, only small nudges: never lean into the next lane's traffic.
	var max_nudge := 0.0 if tight else (0.7 if v < 12.0 else 0.35)
	for n in NUDGES:
		if absf(n) <= max_nudge + 1e-3:
			ends.append({d = n, change = ""})
	# No lane change for the last stretch before the goal.
	for ev in path.events:
		if ev.kind == "goal" and ev.s < 60.0:
			can_change = false
	if can_change:
		var lane := loc.lane()
		var here: Vector3 = net.sample(lane, loc.offset)[0]
		for nb in net.neighbours(lane):
			var o: float = nb.lane.curve.get_closest_offset(nb.lane.to_local(pos))
			var dn: float = (net.sample(nb.lane, o)[0] - here).dot(left)
			ends.append({d = dn, change = "left" if dn > 0.0 else "right"})
	var obstacles := _relevant(path, objects, prediction, pos, v)
	var prev_end: float = chosen.get("d_end", 0.0) if chosen.get("change", "") == "" else 0.0
	var best := {}
	candidates.clear()
	# In-lane candidates first; lane changes only if all of those run into
	# something standing still (a broken-down car, road works).
	ends.sort_custom(func(a, b): return a.change == "" and b.change != "")
	var lane_blocked := true
	for e in ends:
		if e.change != "" and not lane_blocked:
			continue
		for t in (LENGTHS if e.change == "" else [LENGTHS[-1]]):
			var s_end := maxf(v * t, MIN_LENGTH)
			var c := _evaluate(path, obstacles, d0, d0p, e.d, s_end, v)
			var cost: float = c.cost + w_offset * absf(e.d) * (0.0 if e.change != "" else 1.0) \
					+ (w_change if e.change != "" else 0.0) + w_prev * absf(e.d - prev_end) * (0.0 if e.change != "" else 1.0)
			candidates.append({pts = c.pts, cost = cost, ok = c.blocked_at >= REACH, chosen = false})
			if e.change == "" and c.blocked_static >= REACH:
				lane_blocked = false
			if best.is_empty() or cost < best.cost:
				best = {d0 = d0, d0p = d0p, d_end = e.d, s_end = s_end, at = odometer, change = e.change,
						cost = cost, idx = candidates.size() - 1, blocked_at = c.blocked_at}
	candidates[best.idx].chosen = true
	# A lane change is executed by the localizer's blend; keep the lane meanwhile.
	if best.change != "":
		chosen = {d0 = d0, d0p = d0p, d_end = 0.0, s_end = maxf(v * LENGTHS[1], MIN_LENGTH), at = odometer,
				change = best.change, cost = best.cost, blocked_at = best.blocked_at}
	else:
		chosen = best


## What the planner has to steer around: [{kind: "points", pts} or
## {kind: "traj", hyps, radius}].
func _relevant(path: RefPath, objects: Dictionary, prediction: Prediction, pos: Vector3, v: float) -> Array:
	var out := []
	for id in objects:
		var o: Dictionary = objects[id]
		if o.cls == "building":
			continue
		var rel: Vector3 = o.pos - pos
		if rel.length() > REACH + 10.0:
			continue
		var speed: float = o.vel.length()
		var pr := path.project(o.pos)
		if pr.is_empty() or pr.lateral > 10.0:
			continue
		# Stopped in our lane (a queue, a light): wait behind it, unless it
		# has broken down (Behaviour marks those "stalled").
		if o.cls == "vehicle" and speed < 0.6 and pr.lateral < 1.6 and pr.s > 0.0 and not o.get("stalled", false):
			continue
		if speed < 0.6 or o.cls == "obstacle":
			var pts := []
			var step := maxi(1, o.points.size() / 10)
			for k in range(0, o.points.size(), step):
				pts.append(o.points[k])
			# People standing about: keep clear, but never a reason to change lanes.
			out.append({kind = "points", pts = pts, person = o.cls == "pedestrian"})
			continue
		# A car driving our way in our lane: the speed planner follows it.
		var along: float = o.vel.normalized().dot(path.dirs[pr.index]) if speed > 0.1 else 1.0
		if o.cls == "vehicle" and along > 0.8 and pr.lateral < 1.6 and pr.s > 0.0:
			continue
		# Traffic behind us in our lane is its driver's business.
		if o.cls == "vehicle" and pr.lateral < 1.6 and pr.s <= 0.0:
			continue
		# Moving people: stopping for them is the speed planner's job; steering
		# round a pedestrian who is crossing just takes them out of the corridor.
		if o.cls != "vehicle":
			continue
		var hyps := prediction.of(id).filter(func(h): return h.prob >= 0.15) if prediction else []
		if hyps.is_empty():
			continue
		out.append({kind = "traj", hyps = hyps, radius = 1.0 if o.cls == "vehicle" else 0.35,
				long = o.cls == "vehicle"})
	return out


func _evaluate(path: RefPath, obstacles: Array, d0: float, d0p: float, d_end: float, s_end: float, v: float) -> Dictionary:
	var pts := PackedVector3Array()
	var jerk := 0.0
	var clear_cost := 0.0
	var blocked_at := REACH
	var blocked_static := REACH
	var s := 0.0
	var prev_d := d0
	var prev_slope := d0p
	while s <= REACH:
		var i := clampi(int((s - path.s[0]) / RefPath.STEP), 0, path.pts.size() - 1)
		if path.s[i] < s - 1.5:
			break # path ends
		var d := quintic(d0, d0p, d_end, s_end, s)
		var dir: Vector3 = path.dirs[i]
		var c: Vector3 = path.pts[i] + left_of(dir) * d
		pts.append(c)
		var slope := (d - prev_d) / CHECK_STEP
		jerk += pow((slope - prev_slope) / CHECK_STEP, 2) * CHECK_STEP
		prev_slope = slope
		prev_d = d
		var t := s / maxf(v, 2.0)
		var clr := _clearance(c, dir, t, obstacles)
		if minf(clr.x, clr.y) < MARGIN and s < blocked_at:
			blocked_at = s
		if clr.x < MARGIN and s < blocked_static:
			blocked_static = s
		# Keep clear of static things and people; moving cars in the next
		# lane only count if we would actually hit them (blocked_at).
		if clr.x < 1.2:
			clear_cost += (1.2 - clr.x) / (1.0 + t)
		s += CHECK_STEP
	var cost := w_jerk * jerk + w_clear * clear_cost + w_block * (REACH - blocked_at) * 4.0
	return {pts = pts, cost = cost, blocked_at = blocked_at, blocked_static = blocked_static}


## Smallest gap between the ego footprint at `c` (heading `dir`) and
## (x) static things and pedestrians, (y) predicted vehicles, at time t.
func _clearance(c: Vector3, dir: Vector3, t: float, obstacles: Array) -> Vector2:
	var best := INF
	var best_v := INF
	for ob in obstacles:
		if ob.kind == "points":
			for p in ob.pts:
				for k in CIRCLES:
					var q: Vector3 = c + dir * k
					var g := Vector2(p.x - q.x, p.z - q.z).length() - RADIUS
					if ob.get("person", false):
						best_v = minf(best_v, g) # blocks, but isn't "static"
					else:
						best = minf(best, g)
		else:
			var step := clampi(roundi(t / Prediction.DT), 0, Prediction.STEPS)
			for h in ob.hyps:
				var p: Vector3 = h.pts[step]
				var r: float = ob.radius + 0.5 * h.sigma[step]
				var odir := Vector3.ZERO
				if ob.long and step + 1 <= Prediction.STEPS:
					odir = (h.pts[mini(step + 1, Prediction.STEPS)] - h.pts[maxi(step - 1, 0)]).normalized()
				for oc in ([-1.4, 0.0, 1.4] if ob.long else [0.0]):
					var po: Vector3 = p + odir * oc
					for k in CIRCLES:
						var q: Vector3 = c + dir * k
						var g := Vector2(po.x - q.x, po.z - q.z).length() - RADIUS - r
						if ob.long:
							best_v = minf(best_v, g)
						else:
							best = minf(best, g)
	return Vector2(best, best_v)
