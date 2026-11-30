class_name Recorder
extends Node

## Records a scenario run at 10 Hz for the replay viewer (autonomy/replay):
## the ego car (true and estimated pose), the NPC cars and pedestrians around
## it, what the stack tracked and planned, and the lanes nearby. Saved as
## JSON when the run ends (`--record` in batch mode, see Session).

const HZ := 10.0
const RADIUS := 90.0

var ego: VehicleBody3D
var city: Node3D
var network: TrafficNetwork
var frames: Array = []
## Keep only the last this many seconds (0: everything). Interactive runs
## keep 30 s, saved with F9.
var keep_seconds := 0.0
var _timer := 0.0
var _time := 0.0
var _lane_box := Rect2()


func _physics_process(delta: float) -> void:
	if ego == null:
		return
	_time += delta
	_timer -= delta
	if _timer > 0.0:
		return
	_timer = 1.0 / HZ
	var ap: Autopilot = ego.autopilot
	var p := ego.global_position
	var f := ego.global_basis.z
	_lane_box = Rect2(Vector2(p.x, p.z), Vector2.ZERO) if frames.is_empty() else _lane_box.expand(Vector2(p.x, p.z))
	var npcs := []
	for c in get_tree().get_nodes_in_group("cars"):
		if c.visible and c.global_position.distance_to(p) < RADIUS:
			var h: Vector3 = -c.global_basis.z
			npcs.append([_r(c.global_position.x), _r(c.global_position.z), _r(atan2(h.z, h.x)), _r(c.speed), c.blocked_by])
	var peds := []
	for ped in get_tree().get_nodes_in_group("pedestrians"):
		if ped.global_position.distance_to(p) < RADIUS:
			peds.append([_r(ped.global_position.x), _r(ped.global_position.z)])
	var tracks := []
	for id in ap.perception.objects:
		var o: Dictionary = ap.perception.objects[id]
		tracks.append([id, o.cls, _r(o.pos.x), _r(o.pos.z), _r(o.vel.x), _r(o.vel.z), o.get("stalled", false)])
	var path := []
	if ap.path:
		for i in range(0, ap.path.pts.size(), 3):
			path.append([_r(ap.path.pts[i].x), _r(ap.path.pts[i].z)])
	var est := ap.est_pos() if ap.has_method("est_pos") else p
	frames.append({t = snappedf(_time, 0.01), ego = [_r(p.x), _r(p.z), _r(atan2(f.z, f.x)), _r(ego.speed())],
			est = [_r(est.x), _r(est.z)], state = ap.behaviour.state_name(), reason = ap.behaviour.reason,
			target = _r(ap.behaviour.target_speed), npcs = npcs, peds = peds, tracks = tracks, path = path})
	if keep_seconds > 0.0 and frames.size() > keep_seconds * HZ:
		frames.pop_front()


func save(path: String, info: Dictionary) -> void:
	# Lanes in the area the car drove through, as polylines.
	var box := _lane_box.grow(RADIUS)
	var lanes := []
	for lane in network.lanes:
		var pts := []
		var len := network.lane_length(lane)
		var inside := false
		var off := 0.0
		while off <= len:
			var q: Vector3 = network.sample(lane, off)[0]
			inside = inside or box.has_point(Vector2(q.x, q.z))
			pts.append([_r(q.x), _r(q.z)])
			off += 4.0
		if inside:
			lanes.append(pts)
	DirAccess.make_dir_recursive_absolute(path.get_base_dir())
	var f := FileAccess.open(path, FileAccess.WRITE)
	f.store_string(JSON.stringify({info = info, lanes = lanes, frames = frames}))
	f.close()


static func _r(x: float) -> float:
	return snappedf(x, 0.01)
