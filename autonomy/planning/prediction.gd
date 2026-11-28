class_name Prediction
extends RefCounted

## Lane-aware, multi-hypothesis motion prediction.
##
## A tracked vehicle is matched to the lane graph (nearest lane within 2.5 m
## pointing the way it moves). Hypotheses, each a trajectory sampled every DT
## seconds for HORIZON seconds with a growing position uncertainty:
##   - follow the lane, branching at every fork into the successors (straight
##     more likely; the track's yaw rate shifts weight towards the turn it is
##     already making);
##   - change lanes, when the car is moving sideways towards a neighbour lane
##     (the cut-in cue), more likely the faster it drifts and the further off
##     its own centre it already is;
##   - keep going as the tracker's own motion model says (CTRV / CV), with a
##     small weight, for whatever the map doesn't explain.
## Pedestrians and anything not on a lane: constant velocity.

const HORIZON := 4.0
const DT := 0.25
const STEPS := 16 # HORIZON / DT

var network: TrafficNetwork
## id -> Array of {prob, kind, pts: PackedVector3Array (STEPS + 1 points, k*DT s
## ahead), sigma: PackedFloat32Array (lateral position uncertainty, m, 1 sigma)}.
## Along-track uncertainty (speed changes) is larger, but what decides whether
## a car gets into our way is where it is across the road.
var predictions := {}


func _init(net: TrafficNetwork) -> void:
	network = net


func update(objects: Dictionary) -> void:
	predictions.clear()
	for id in objects:
		var o: Dictionary = objects[id]
		if o.cls == "building":
			continue
		if o.cls == "vehicle":
			predictions[id] = _vehicle(o)
		else:
			predictions[id] = [_kinematic(o, 1.0, "cv", 0.3 if o.cls == "pedestrian" else 0.1)]


## Hypotheses for `id` (empty if unknown).
func of(id: int) -> Array:
	return predictions.get(id, [])


func _vehicle(o: Dictionary) -> Array:
	var vel: Vector3 = o.vel
	var speed := vel.length()
	if speed < 1.0:
		return [_kinematic(o, 1.0, "static", 0.2)]
	var dir := vel / speed
	var m: Dictionary = network.match_lane(o.pos, dir, 2.5, 0.7)
	if m.is_empty():
		return [_kinematic(o, 1.0, "ctrv", 0.4)]
	var lane: RoadLane = m.lane
	var off: float = m.offset
	var lane_dir: Vector3 = network.sample(lane, off)[1]
	var left := Vector3(lane_dir.z, 0.0, -lane_dir.x) # UP x dir
	var d: float = (o.pos - network.sample(lane, off)[0]).dot(left) # + = left of centre
	var v_lat := vel.dot(left)
	var hyps := []
	# Lane change: drifting sideways, towards a neighbour on that side.
	var p_change := 0.0
	var change_to: RoadLane = null
	# Needs a clear drift and to be off centre that way already: a tracker's
	# lateral velocity wobbles by a few tenths of a m/s on a straight car.
	if absf(v_lat) > 0.5 and d * signf(v_lat) > 0.3:
		for n in network.neighbours(lane):
			if n.left == (v_lat > 0.0):
				change_to = n.lane
		if change_to:
			p_change = clampf((absf(v_lat) - 0.3) / 1.0 + (d * signf(v_lat) - 0.3) / 1.5, 0.0, 0.85)
	var p_rest := 1.0 - p_change
	var p_model := 0.1 * p_rest
	var branches := _branches(lane, off, speed * HORIZON + 5.0, o.get("yaw_rate", 0.0))
	for b in branches:
		hyps.append(_along(b.lanes, off, speed, d, 0.0, (p_rest - p_model) * b.prob, "lane"))
	if change_to:
		var off2 := change_to.curve.get_closest_offset(change_to.to_local(o.pos))
		var d2: float = (o.pos - network.sample(change_to, off2)[0]).dot(left)
		var t_change := clampf(absf(d2) / maxf(absf(v_lat), 0.5), 1.0, 4.0)
		var b2 := _branches(change_to, off2, speed * HORIZON + 5.0, 0.0)
		hyps.append(_along(b2[0].lanes, off2, speed, d2, t_change, p_change, "lane_change"))
	hyps.append(_kinematic(o, p_model, "ctrv", 0.4))
	return hyps


## Lane sequences ahead of (lane, off) up to `reach` m: [{lanes, prob}].
func _branches(lane: RoadLane, off: float, reach: float, yaw_rate: float) -> Array:
	var out := []
	var frontier := [{lanes = [lane], prob = 1.0, left = reach - (network.lane_length(lane) - off)}]
	while not frontier.is_empty():
		var f: Dictionary = frontier.pop_back()
		var last: RoadLane = f.lanes[-1]
		var succ := network.npc_successors(last)
		if f.left <= 0.0 or succ.is_empty() or f.lanes.size() > 6:
			out.append(f)
			continue
		var weights := []
		var total := 0.0
		for s in succ:
			var w := 2.0 if s.turn == "straight" else 1.0
			# Already turning? Favour that way (yaw rate > 0 turns left here).
			if s.turn == "left":
				w *= 1.0 + clampf(yaw_rate * 6.0, -0.8, 3.0)
			elif s.turn == "right":
				w *= 1.0 + clampf(-yaw_rate * 6.0, -0.8, 3.0)
			weights.append(w)
			total += w
		for i in succ.size():
			var lanes: Array = f.lanes.duplicate()
			lanes.append(succ[i].lane)
			frontier.append({lanes = lanes, prob = f.prob * weights[i] / total,
					left = f.left - network.lane_length(succ[i].lane)})
	# Keep the likeliest few.
	out.sort_custom(func(a, b): return a.prob > b.prob)
	out = out.slice(0, 3)
	var s := 0.0
	for b in out:
		s += b.prob
	for b in out:
		b.prob /= s
	return out


## Drive along `lanes` from `off` at constant `speed`, starting `d0` m left
## of the centre line and closing that offset over `t_blend` s (0: keep it,
## fading slowly).
func _along(lanes: Array, off: float, speed: float, d0: float, t_blend: float, prob: float, kind: String) -> Dictionary:
	var pts := PackedVector3Array()
	var sig := PackedFloat32Array()
	for k in STEPS + 1:
		var t := k * DT
		# Walk the lane sequence to the distance driven by then.
		var s := off + speed * t
		var idx := 0
		while idx < lanes.size() - 1 and s > network.lane_length(lanes[idx]):
			s -= network.lane_length(lanes[idx])
			idx += 1
		var sp: Array = network.sample(lanes[idx], s)
		var dir: Vector3 = sp[1]
		var left := Vector3(dir.z, 0.0, -dir.x)
		var d := d0 * (1.0 - smoothstep(0.0, 1.0, t / t_blend)) if t_blend > 0.0 else d0 * exp(-t / 1.5)
		pts.append(sp[0] + left * d)
		sig.append(0.25 + 0.12 * t)
	return {prob = prob, kind = kind, pts = pts, sigma = sig}


## The tracker's own model rolled out: CTRV if it has a yaw rate, else CV.
func _kinematic(o: Dictionary, prob: float, kind: String, sigma_rate: float) -> Dictionary:
	var pts := PackedVector3Array()
	var sig := PackedFloat32Array()
	var p: Vector3 = o.pos
	var v: Vector3 = o.vel
	var w: float = o.get("yaw_rate", 0.0) if kind == "ctrv" else 0.0
	var speed := v.length()
	var psi := atan2(v.z, v.x)
	for k in STEPS + 1:
		var t := k * DT
		var q := p
		if absf(w) > 1e-3 and speed > 0.5:
			q.x += speed / w * (sin(psi + w * t) - sin(psi))
			q.z += speed / w * (-cos(psi + w * t) + cos(psi))
		else:
			q += v * t
		pts.append(q)
		sig.append(0.2 + sigma_rate * t)
	return {prob = prob, kind = kind, pts = pts, sigma = sig}
