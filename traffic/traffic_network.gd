class_name TrafficNetwork
extends Node3D

## Lane graph over every RoadLane in the scene, built at startup.
##
## The road addon does not link lanes across RoadContainers or through junction
## prefabs, so this node does it: lane ends are joined to lane starts (or merge
## points) found nearby, and each junction in the "junctions" group gets its
## own connector lanes for every straight / left / right movement. The prefab's
## own junction lanes are taken out of the lane group.
##
## Lanes ending at a junction get metadata other code can read:
##   "junction"     the junction RoadContainer
##   "arm"          index of the arm the lane arrives on
##   "signal"       its TrafficLightController (signalized junctions only)
##   "stop_offset"  where a car's centre should stop, as a lane offset
##   "yield_at"     the roundabout to yield at (roundabouts only)
## Connector lanes carry "turn" ("straight", "left", "right") and "npc_ok".

signal built
## Two vehicles touched this tick: `a` is an NPC car, `b` another NPC car or
## the ego; `speed` is how fast they closed in, m/s.
signal crash(a: Node3D, b: Node3D, speed: float)

const LINK_DIST := 1.5
const JUNCTION_GROUP := "junctions"
const ROUNDABOUT_GROUP := "roundabouts"

@export var lane_group := "road_lanes"
@export var default_speed_limit := 13.9
## Junction connector limits: an upper bound, curves set the real speed.
@export var turn_speed := 10.0
@export var straight_junction_speed := 13.9
## How far behind the stop line a car's centre stops.
@export var stop_margin := 2.6

## Every lane cars may drive on, connectors included.
var lanes: Array[RoadLane] = []
var is_built := false

var _succ := {} # RoadLane -> Array of {lane, offset, turn}
var _diverge := {} # RoadLane -> Array of {at, lane}
var _neighbours := {} # RoadLane -> Array of {lane, left}
var _length := {} # RoadLane -> float
var _speed := {} # RoadLane -> float
var _bounds := {} # RoadLane -> AABB
var _feeders := {} # RoadLane -> how many lanes run into it
var _npc_succ := {} # RoadLane -> cached npc_successors()
## Lanes pre-sampled every SAMPLE_STEP m in world space (roads never move), so
## sample() is an array lookup instead of two curve walks.
var _pts := {} # RoadLane -> PackedVector3Array
const SAMPLE_STEP := 0.5

## Actor grid: every car, the ego, pedestrians and obstacles as oriented boxes
## in GRID_CELL m buckets, rebuilt once per physics tick before anyone moves.
## NPC cars look for their leader here instead of firing physics probes.
const GRID_CELL := 8.0
var actors_tick := -1
var _cars: Array = [] # NPC car nodes (registered by the cars themselves)
var _cars_by_lane := {} # RoadLane -> Array of driving NPC cars, this tick
var _static_count := -1


func _enter_tree() -> void:
	add_to_group("traffic_network")
	# Rebuild the actor grid before any car or the ego runs its tick.
	process_physics_priority = -100


func _ready() -> void:
	# Road containers build their lanes during their own _ready.
	await get_tree().process_frame
	await get_tree().process_frame
	build()


func build() -> void:
	var junctions := get_tree().get_nodes_in_group(JUNCTION_GROUP)
	var plain: Array[RoadLane] = []
	for node in get_tree().get_nodes_in_group(lane_group):
		if not node is RoadLane or node.get_parent() == self:
			continue
		var j := _junction_of(node)
		if j and not j.is_in_group(ROUNDABOUT_GROUP):
			node.remove_from_group(lane_group)
			continue
		plain.append(node)
	for lane in plain:
		_register(lane)

	for lane in plain:
		_link_lane(lane, plain)
	for j in junctions:
		if j.is_in_group(ROUNDABOUT_GROUP):
			_mark_roundabout(j, plain)
		else:
			_build_junction(j, plain)
	for lane in plain:
		_find_neighbours(lane, plain)
	_index_merges()

	var dead := lanes.filter(func(l): return _succ[l].is_empty())
	if not dead.is_empty():
		push_warning("TrafficNetwork: %d lanes lead nowhere, e.g. %s" % [dead.size(), dead[0].get_path()])
	is_built = true
	built.emit()


## Lanes a car can continue onto from the end of `lane`:
## Array of {lane: RoadLane, offset: float, turn: String}.
func successors(lane: RoadLane) -> Array:
	return _succ.get(lane, [])


## Successors NPC traffic may use (no conflicting left turns at signals).
func npc_successors(lane: RoadLane) -> Array:
	if not _npc_succ.has(lane):
		_npc_succ[lane] = successors(lane).filter(func(s): return s.lane.get_meta("npc_ok", true))
	return _npc_succ[lane]


## Lanes branching off part way along `lane` (e.g. an off-ramp): Array of {at, lane}.
func diverges(lane: RoadLane) -> Array:
	return _diverge.get(lane, [])


## Parallel lanes going the same way: Array of {lane, left: bool}.
func neighbours(lane: RoadLane) -> Array:
	return _neighbours.get(lane, [])


## True if another lane merges into the lane `lane` runs into (an on-ramp
## taper): the end of `lane` is a merge zone.
func merges_at_end(lane: RoadLane) -> bool:
	if _feeders.is_empty():
		for l in lanes:
			for s in successors(l):
				_feeders[s.lane] = _feeders.get(s.lane, 0) + 1
	for s in successors(lane):
		if _feeders.get(s.lane, 0) > 1 and not s.lane.has_meta("turn"):
			return true
	return false


func lane_length(lane: RoadLane) -> float:
	return _length.get(lane, lane.curve.get_baked_length())


## Speed limit in m/s, from the lane or the nearest ancestor with "speed_limit".
func speed_limit(lane: RoadLane) -> float:
	if lane in _speed:
		return _speed[lane]
	var node: Node = lane
	while node:
		if node.has_meta("speed_limit"):
			return node.get_meta("speed_limit")
		node = node.get_parent()
	return default_speed_limit


## Point and unit direction at `offset` along `lane`, in world space.
func sample(lane: RoadLane, offset: float) -> Array:
	var pts: PackedVector3Array = _pts.get(lane, PackedVector3Array())
	if pts.is_empty():
		return _sample_curve(lane, offset)
	var len: float = _length[lane]
	offset = clampf(offset, 0.0, len)
	var n := pts.size()
	var f := offset / SAMPLE_STEP
	var i := mini(int(f), n - 2)
	var a := pts[i].lerp(pts[i + 1], f - i)
	# Direction over the next half meter, like the curve version.
	var o2 := offset + 0.5
	var b: Vector3
	if o2 > len:
		var ob := maxf(offset - 0.5, 0.0) / SAMPLE_STEP
		var j := mini(int(ob), n - 2)
		b = a + (a - pts[j].lerp(pts[j + 1], ob - j))
	else:
		var fb := o2 / SAMPLE_STEP
		var j := mini(int(fb), n - 2)
		b = pts[j].lerp(pts[j + 1], fb - j)
	return [a, (b - a).normalized()]


## Just the point at `offset` (no direction), cheaper than sample().
func point_at(lane: RoadLane, offset: float) -> Vector3:
	var pts: PackedVector3Array = _pts.get(lane, PackedVector3Array())
	if pts.is_empty():
		return lane.to_global(lane.curve.sample_baked(clampf(offset, 0.0, lane_length(lane))))
	var f := clampf(offset, 0.0, _length[lane]) / SAMPLE_STEP
	var i := mini(int(f), pts.size() - 2)
	return pts[i].lerp(pts[i + 1], f - i)


func _sample_curve(lane: RoadLane, offset: float) -> Array:
	var len := lane_length(lane)
	offset = clampf(offset, 0.0, len)
	var a := lane.to_global(lane.curve.sample_baked(offset))
	var b := lane.to_global(lane.curve.sample_baked(minf(offset + 0.5, len)))
	if offset + 0.5 > len:
		b = a + (a - lane.to_global(lane.curve.sample_baked(maxf(offset - 0.5, 0.0))))
	return [a, (b - a).normalized()]


## Nearest lane to `pos` and the offset on it, as {lane, offset, distance}.
func nearest(pos: Vector3, max_distance := 10.0) -> Dictionary:
	var best := {}
	var best_d := max_distance
	for lane in lanes:
		if not _bounds[lane].grow(max_distance).has_point(pos):
			continue
		var off := lane.curve.get_closest_offset(lane.to_local(pos))
		var d := lane.to_global(lane.curve.sample_baked(off)).distance_to(pos)
		if d < best_d:
			best_d = d
			best = {lane = lane, offset = off, distance = d}
	return best


## Nearest lane within `max_distance` of `pos` whose direction there is within
## acos(min_dot) of `dir`: {lane, offset, distance} or {}. Junction connector
## lanes count too (a car in a junction is on one).
func match_lane(pos: Vector3, dir: Vector3, max_distance := 2.5, min_dot := 0.7) -> Dictionary:
	var best := {}
	var best_score := INF
	for lane in lanes:
		if not _bounds[lane].grow(max_distance).has_point(pos):
			continue
		var off := lane.curve.get_closest_offset(lane.to_local(pos))
		var sp := sample(lane, off)
		var d: float = (sp[0] as Vector3).distance_to(pos)
		var dot: float = (sp[1] as Vector3).dot(dir)
		if d > max_distance or dot < min_dot:
			continue
		var score := d + (1.0 - dot) * 4.0
		if score < best_score:
			best_score = score
			best = {lane = lane, offset = off, distance = d}
	return best


func _register(lane: RoadLane) -> void:
	lanes.append(lane)
	_succ[lane] = []
	_length[lane] = lane.curve.get_baked_length()
	var box := AABB(lane.get_lane_start(), Vector3.ZERO)
	for p in lane.curve.get_baked_points():
		box = box.expand(lane.to_global(p))
	_bounds[lane] = box
	var len: float = _length[lane]
	var pts := PackedVector3Array()
	var n := int(ceil(len / SAMPLE_STEP)) + 1
	pts.resize(n + 1)
	var xf := lane.global_transform
	for i in n + 1:
		pts[i] = xf * lane.curve.sample_baked(minf(i * SAMPLE_STEP, len))
	_pts[lane] = pts


func _junction_of(node: Node) -> Node:
	while node:
		if node.is_in_group(JUNCTION_GROUP):
			return node
		node = node.get_parent()
	return null


## Join the end of `lane` to lanes that start or run past there, and record
## lanes that split off from it part way along.
func _link_lane(lane: RoadLane, pool: Array[RoadLane]) -> void:
	var len: float = _length[lane]
	var end: Array = sample(lane, len)
	var start: Array = sample(lane, 0.0)
	for other in pool:
		if other == lane:
			continue
		# lane end -> other (its start, or a merge point along it)
		if _bounds[other].grow(LINK_DIST).has_point(end[0]):
			var off := other.curve.get_closest_offset(other.to_local(end[0]))
			var hit: Array = sample(other, off)
			if hit[0].distance_to(end[0]) < LINK_DIST and off < _length[other] - 0.5 \
					and hit[1].dot(end[1]) > 0.7:
				_succ[lane].append({lane = other, offset = off, turn = "straight"})
		# other starts part way along lane -> diverge
		var other_start := other.get_lane_start()
		if _bounds[lane].grow(LINK_DIST).has_point(other_start):
			var off := lane.curve.get_closest_offset(lane.to_local(other_start))
			var hit: Array = sample(lane, off)
			if hit[0].distance_to(other_start) < LINK_DIST and off > 0.5 and off < len - 0.5 \
					and sample(other, 0.0)[1].dot(hit[1]) > 0.7:
				_diverge.get_or_add(lane, []).append({at = off, lane = other})
	# Explicit side links to a lane that starts beside this one part way along
	# (the off-ramp prefab's exit lane).
	for path in [lane.lane_right, lane.lane_left]:
		var side := lane.get_node_or_null(path) as RoadLane
		if side == null or side not in _length:
			continue
		var side_start: Array = sample(side, 0.0)
		var off := lane.curve.get_closest_offset(lane.to_local(side_start[0]))
		var parallel: bool = side_start[0].distance_to(start[0]) < 5.0 \
				and side.get_lane_end().distance_to(end[0]) < 5.0
		if not parallel and off > 0.5 and off < len - 0.5 and side_start[1].dot(sample(lane, off)[1]) > 0.7:
			_diverge.get_or_add(lane, []).append({at = off, lane = side})


func _find_neighbours(lane: RoadLane, pool: Array[RoadLane]) -> void:
	var mid: Array = sample(lane, _length[lane] / 2.0)
	var found := []
	for other in pool:
		if other == lane or not _bounds[other].grow(6.0).has_point(mid[0]):
			continue
		var off := other.curve.get_closest_offset(other.to_local(mid[0]))
		var hit: Array = sample(other, off)
		var d: float = hit[0].distance_to(mid[0])
		if d > 2.5 and d < 5.5 and hit[1].dot(mid[1]) > 0.9:
			found.append({lane = other, left = mid[1].cross(hit[0] - mid[0]).y > 0})
	_neighbours[lane] = found


## Arms of a junction: Array of {pos (edge point), dir (unit, outwards)}.
func _arms(junction: Node3D) -> Array:
	var out := []
	for path in junction.edge_rp_locals:
		var rp: Node3D = junction.get_node(path)
		var dir := rp.global_position - junction.global_position
		dir.y = 0
		if dir.length() > 5.0:
			out.append({pos = rp.global_position, dir = dir.normalized()})
	return out


## Lanes ending (incoming) or starting (outgoing) at each arm, inner lane first.
func _lanes_at_arms(junction: Node3D, arms: Array, pool: Array[RoadLane]) -> Array:
	var result := []
	for arm in arms:
		var incoming := []
		var outgoing := []
		for lane in pool:
			if _junction_of(lane) == junction:
				continue
			for pair in [[lane.get_lane_end(), incoming], [lane.get_lane_start(), outgoing]]:
				var p: Vector3 = pair[0]
				var rel: Vector3 = p - arm.pos
				rel.y = 0
				if absf(rel.dot(arm.dir)) < 1.0 and rel.length() < 12.0:
					pair[1].append({lane = lane, lateral = rel.length()})
		incoming.sort_custom(func(a, b): return a.lateral < b.lateral)
		outgoing.sort_custom(func(a, b): return a.lateral < b.lateral)
		result.append({incoming = incoming.map(func(e): return e.lane),
				outgoing = outgoing.map(func(e): return e.lane)})
	return result


func _build_junction(junction: Node3D, pool: Array[RoadLane]) -> void:
	var arms := _arms(junction)
	var at_arms := _lanes_at_arms(junction, arms, pool)
	var controller := junction.get_node_or_null("TrafficLights") as TrafficLightController
	for a in arms.size():
		var incoming: Array = at_arms[a].incoming
		for lane in incoming:
			_mark_approach(lane, junction, a, controller)
		for b in arms.size():
			if a == b:
				continue
			var outgoing: Array = at_arms[b].outgoing
			if incoming.is_empty() or outgoing.is_empty():
				continue
			var d_in: Vector3 = -arms[a].dir
			var d_out: Vector3 = arms[b].dir
			var side := d_in.cross(d_out).y
			var turn := ""
			var pairs := []
			if d_in.dot(d_out) > 0.7:
				turn = "straight"
				for i in mini(incoming.size(), outgoing.size()):
					pairs.append([incoming[i], outgoing[i]])
			elif side > 0.7:
				turn = "left"
				pairs.append([incoming[0], outgoing[0]])
			elif side < -0.7:
				turn = "right"
				pairs.append([incoming[-1], outgoing[-1]])
			else:
				continue
			var npc_ok := turn != "left" or controller == null or controller.arm_has_own_phase(a)
			for pair in pairs:
				var c := _make_connector(pair[0], pair[1], turn, "%s_%d%d" % [junction.name, a, b])
				c.set_meta("npc_ok", npc_ok)
				c.set_meta("junction", junction)
				_succ[pair[0]].append({lane = c, offset = 0.0, turn = turn})
				_succ[c] = [{lane = pair[1], offset = 0.0, turn = "straight"}]


func _mark_approach(lane: RoadLane, junction: Node3D, arm: int, controller: TrafficLightController) -> void:
	lane.set_meta("junction", junction)
	lane.set_meta("arm", arm)
	if controller:
		var edge_dist := lane.get_lane_end().distance_to(junction.global_position)
		var back := controller.stop_line_distance - edge_dist + stop_margin
		lane.set_meta("signal", controller)
		lane.set_meta("stop_offset", maxf(_length[lane] - back, 0.0))


func _mark_roundabout(junction: Node3D, pool: Array[RoadLane]) -> void:
	var arms := _arms(junction)
	var at_arms := _lanes_at_arms(junction, arms, pool)
	for a in arms.size():
		for lane in at_arms[a].incoming:
			lane.set_meta("junction", junction)
			lane.set_meta("arm", a)
			lane.set_meta("yield_at", junction)


func _make_connector(from: RoadLane, to: RoadLane, turn: String, base_name: String) -> RoadLane:
	var p0: Array = sample(from, _length[from])
	var p3: Array = sample(to, 0.0)
	var chord: float = p0[0].distance_to(p3[0])
	# Quintic Hermite with zero second derivative at both ends: the curvature
	# ramps up from zero and back down (like a clothoid), so there is no
	# steering step entering or leaving the turn.
	var k := chord
	var a: Vector3 = p0[0]
	var b: Vector3 = p3[0]
	var ma: Vector3 = p0[1] * k
	var mb: Vector3 = p3[1] * k
	var curve := Curve3D.new()
	curve.bake_interval = 0.5
	var n := maxi(int(chord / 0.6), 12)
	for i in n + 1:
		var t := float(i) / n
		var t3 := t * t * t
		var t4 := t3 * t
		var t5 := t4 * t
		var p: Vector3 = (1.0 - 10.0 * t3 + 15.0 * t4 - 6.0 * t5) * a + (t - 6.0 * t3 + 8.0 * t4 - 3.0 * t5) * ma \
				+ (-4.0 * t3 + 7.0 * t4 - 3.0 * t5) * mb + (10.0 * t3 - 15.0 * t4 + 6.0 * t5) * b
		curve.add_point(to_local(p))
	var lane := RoadLane.new()
	lane.name = base_name + "_" + turn
	lane.curve = curve
	lane.auto_free_vehicles = false
	lane.set_meta("turn", turn)
	add_child(lane, true)
	lane.add_to_group(lane_group)
	_register(lane)
	_speed[lane] = straight_junction_speed if turn == "straight" else turn_speed
	return lane


# --- actor grid -------------------------------------------------------------------
#
# Actors are stored in parallel packed arrays (index = actor id this tick);
# grid cells hold actor ids. Static obstacles live in their own grid, built
# once (and again whenever the "obstacles" group changes size).

func register_car(car: Node3D) -> void:
	if not car in _cars:
		_cars.append(car)


func unregister_car(car: Node3D) -> void:
	_cars.erase(car)


## NPC cars currently registered (driving or wrecked).
func cars() -> Array:
	return _cars


func _physics_process(_delta: float) -> void:
	if is_built:
		var t0 := Prof.begin()
		_rebuild_actors()
		Prof.end("actor_grid", t0)


class ActorSet:
	var pos := PackedVector3Array()
	var fwd := PackedVector3Array()
	var half := PackedVector2Array() # (half length, half width)
	var kind := PackedStringArray()
	var node: Array = []
	var car: Array = []
	var grid := {} # Vector2i -> Array[int]

	func clear() -> void:
		pos.clear()
		fwd.clear()
		half.clear()
		kind.clear()
		node.clear()
		car.clear()
		grid.clear()

	func add(p: Vector3, f: Vector3, hl: float, hw: float, k: String, n: Object, c: Object) -> void:
		var id := pos.size()
		pos.append(p)
		fwd.append(f)
		half.append(Vector2(hl, hw))
		kind.append(k)
		node.append(n)
		car.append(c)
		var reach := maxf(hl, hw)
		var x0 := floori((p.x - reach) / GRID_CELL)
		var x1 := floori((p.x + reach) / GRID_CELL)
		var z0 := floori((p.z - reach) / GRID_CELL)
		var z1 := floori((p.z + reach) / GRID_CELL)
		for x in range(x0, x1 + 1):
			for z in range(z0, z1 + 1):
				var cell := Vector2i(x, z)
				var b: Variant = grid.get(cell)
				if b == null:
					grid[cell] = [id]
				else:
					b.append(id)

	## Nearest actor id whose box is within `radius` of `point`, or -1.
	func near(point: Vector3, radius: float, exclude: Object, kinds: PackedStringArray) -> int:
		var x0 := floori((point.x - radius) / GRID_CELL)
		var x1 := floori((point.x + radius) / GRID_CELL)
		var z0 := floori((point.z - radius) / GRID_CELL)
		var z1 := floori((point.z + radius) / GRID_CELL)
		var best := -1
		var best_d := radius * radius
		for x in range(x0, x1 + 1):
			for z in range(z0, z1 + 1):
				var b: Variant = grid.get(Vector2i(x, z))
				if b == null:
					continue
				for id: int in b:
					var rel := point - pos[id]
					if absf(rel.y) > 2.5:
						continue
					var f := fwd[id]
					var h := half[id]
					var dx := maxf(absf(rel.x * f.x + rel.z * f.z) - h.x, 0.0)
					var dz := maxf(absf(rel.x * f.z - rel.z * f.x) - h.y, 0.0)
					var d := dx * dx + dz * dz
					if d < best_d and node[id] != exclude and (kinds.is_empty() or kind[id] in kinds):
						best_d = d
						best = id
		return best

	func record(id: int) -> Dictionary:
		var f := fwd[id]
		return {node = node[id], pos = pos[id], fwd = f, right = Vector3(f.z, 0.0, -f.x),
				half_len = half[id].x, half_wid = half[id].y, kind = kind[id], car = car[id]}


var _dyn := ActorSet.new()
var _static := ActorSet.new()


func _rebuild_actors() -> void:
	actors_tick = Engine.get_physics_frames()
	_dyn.clear()
	_cars_by_lane.clear()
	for car in _cars:
		if is_instance_valid(car) and car.visible:
			car.add_to_actors(_dyn)
			if not car.wrecked and car.lane:
				_cars_by_lane.get_or_add(car.lane, []).append(car)
	for ego in get_tree().get_nodes_in_group("ego"):
		var xf: Transform3D = (ego as Node3D).global_transform
		var f := xf.basis.z
		f.y = 0.0
		_dyn.add(xf.origin, f.normalized(), 2.0, 0.95, "ego", ego, null)
	for ped in get_tree().get_nodes_in_group("pedestrians"):
		_dyn.add((ped as Node3D).global_position, Vector3.FORWARD, 0.3, 0.3, "pedestrian", ped, null)
	_detect_crashes()
	var count := get_tree().get_node_count_in_group("obstacles")
	if count != _static_count:
		_static_count = count
		_static.clear()
		for body in get_tree().get_nodes_in_group("obstacles"):
			_add_obstacle(body)


## Oriented boxes for an obstacle body, from its collision shapes.
func _add_obstacle(body: Node) -> void:
	var k := "parked" if body.is_in_group("vehicles") else "obstacle"
	for cs in body.find_children("*", "CollisionShape3D", true, false):
		var shape: Shape3D = cs.shape
		var xf: Transform3D = cs.global_transform
		var hl := 0.4
		var hw := 0.4
		if shape is BoxShape3D:
			var size: Vector3 = (shape as BoxShape3D).size * xf.basis.get_scale()
			hl = size.z / 2.0
			hw = size.x / 2.0
		elif shape is CylinderShape3D:
			hl = (shape as CylinderShape3D).radius
			hw = hl
		elif shape is SphereShape3D:
			hl = (shape as SphereShape3D).radius
			hw = hl
		elif shape is CapsuleShape3D:
			hl = (shape as CapsuleShape3D).radius
			hw = hl
		var f := xf.basis.z.normalized()
		f.y = 0.0
		f = f.normalized() if f.length() > 0.01 else Vector3.BACK
		_static.add(xf.origin, f, hl, hw, k, body, null)


## The nearest actor (other than `exclude`) whose box comes within `radius`
## of `point` (and within 2.5 m vertically), as a record {node, pos, fwd,
## right, half_len, half_wid, kind, car}, or {}. `kinds` filters by kind:
## "car", "ego", "pedestrian", "obstacle", "parked".
func actor_near(point: Vector3, radius: float, exclude: Object = null, kinds := PackedStringArray()) -> Dictionary:
	if actors_tick != Engine.get_physics_frames():
		_rebuild_actors()
	var id := _dyn.near(point, radius, exclude, kinds)
	var sid := _static.near(point, radius, exclude, kinds)
	if sid >= 0:
		var rel := point - _static.pos[sid]
		if id < 0 or rel.length_squared() < (point - _dyn.pos[id]).length_squared():
			return _static.record(sid)
	return _dyn.record(id) if id >= 0 else {}


## This tick's moving actors (cars, ego, pedestrians) as records.
func actors() -> Array:
	if actors_tick != Engine.get_physics_frames():
		_rebuild_actors()
	var out := []
	for i in _dyn.pos.size():
		out.append(_dyn.record(i))
	return out


# --- merges ----------------------------------------------------------------------
#
# A merge is a lane fed by more than one lane: either they all end where it
# starts (an on-ramp taper into the next highway lane), or one joins part way
# along it. Each feeder's join point is its own end; for a part-way join the
# lane itself is a feeder too, up to the join offset. The feeder with the
# highest speed limit is the through lane (it goes first in a tie).

var _merge_of := {} # feeder lane -> merge record {into, at, feeders: [{lane, end}], through}


func _index_merges() -> void:
	var feeds := {} # into -> Array of {lane, at}
	for l in lanes:
		if l.has_meta("turn"):
			continue
		for s in successors(l):
			if not s.lane.has_meta("turn"):
				feeds.get_or_add(s.lane, []).append({lane = l, at = s.offset})
	for into in feeds:
		var list: Array = feeds[into]
		if list.size() < 2 and not list.any(func(f): return f.at > 0.5):
			continue
		var feeders := []
		var at := 0.0
		for f in list:
			feeders.append({lane = f.lane, end = lane_length(f.lane)})
			at = maxf(at, f.at)
		if at > 0.5:
			feeders.append({lane = into, end = at}) # joined part way along
		var through: RoadLane = feeders[0].lane
		for f in feeders:
			if speed_limit(f.lane) > speed_limit(through):
				through = f.lane
		var rec := {into = into, at = at, feeders = feeders, through = through}
		for f in feeders:
			_merge_of[f.lane] = rec


## For a car on `lane` at `offset`: the merge it is heading for, as
## {rec, to_join, ramp: bool}, or {}.
func merge_info(lane: RoadLane, offset: float) -> Dictionary:
	if not lane in _merge_of:
		return {}
	var rec: Dictionary = _merge_of[lane]
	for f in rec.feeders:
		if f.lane == lane:
			if offset > f.end + 1.0:
				return {}
			return {rec = rec, to_join = f.end - offset, ramp = lane != rec.through}
	return {}


## Cars heading for the same join as `info` (merge_info()), on any feeder:
## Array of {node, to_join, v, half}. The ego counts too.
func merge_partners(info: Dictionary) -> Array:
	var out := []
	var rec: Dictionary = info.rec
	for f in rec.feeders:
		for car in _cars_by_lane.get(f.lane, []):
			if car.offset <= f.end + 1.0:
				out.append({node = car, to_join = f.end - car.offset, v = car.speed, half = car._half_length})
	for ego in get_tree().get_nodes_in_group("ego"):
		var p: Vector3 = (ego as Node3D).global_position
		for f in rec.feeders:
			var l: RoadLane = f.lane
			if not _bounds[l].grow(3.0).has_point(p):
				continue
			var off := l.curve.get_closest_offset(l.to_local(p))
			if point_at(l, off).distance_to(p) > 2.5 or off > f.end + 1.0:
				continue
			out.append({node = ego, to_join = f.end - off, v = (ego as RigidBody3D).linear_velocity.length(), half = 2.0})
			break
	return out


# --- crashes --------------------------------------------------------------------
#
# NPC cars drive kinematically, and two kinematic bodies never collide. So
# overlaps are found here, box against box on the actor grid, and the cars
# involved become real rigid bodies (crash()). Against the ego the check runs
# with a small margin: the NPC turns dynamic just before they touch, so the
# contact is resolved with real masses instead of an infinitely heavy NPC
# shoving the ego (which once launched it off the road).

const CRASH_MARGIN_EGO := 0.25


func _detect_crashes() -> void:
	var n := _dyn.pos.size()
	for i in n:
		var ki := _dyn.kind[i]
		if ki != "car":
			continue
		var a: Node3D = _dyn.node[i]
		var p := _dyn.pos[i]
		var reach := _dyn.half[i].length() + 3.0
		var seen := {}
		for x in range(floori((p.x - reach) / GRID_CELL), floori((p.x + reach) / GRID_CELL) + 1):
			for z in range(floori((p.z - reach) / GRID_CELL), floori((p.z + reach) / GRID_CELL) + 1):
				var b: Variant = _dyn.grid.get(Vector2i(x, z))
				if b == null:
					continue
				for j: int in b:
					if j == i or j in seen:
						continue
					seen[j] = true
					var kj := _dyn.kind[j]
					if kj == "car" and j < i:
						continue # each pair once
					if kj != "car" and kj != "ego":
						continue
					var other: Node3D = _dyn.node[j]
					if kj == "car" and a.wrecked and other.wrecked:
						continue # both already physical: Jolt handles it
					if kj == "ego" and a.wrecked:
						continue
					if absf(p.y - _dyn.pos[j].y) > 2.5:
						continue
					var margin := CRASH_MARGIN_EGO if kj == "ego" else 0.0
					if _obb_overlap(p, _dyn.fwd[i], _dyn.half[i] + Vector2(margin, margin), _dyn.pos[j], _dyn.fwd[j], _dyn.half[j]):
						var va: Vector3 = a.velocity()
						var vb: Vector3 = other.velocity() if kj == "car" else (other as RigidBody3D).linear_velocity
						crash.emit(a, other, (va - vb).length())
						a.crash(vb)
						if kj == "car":
							other.crash(va)


## Do two oriented rectangles (centre, unit forward, half length/width) overlap? (SAT)
static func _obb_overlap(pa: Vector3, fa: Vector3, ha: Vector2, pb: Vector3, fb: Vector3, hb: Vector2) -> bool:
	var d := Vector2(pb.x - pa.x, pb.z - pa.z)
	var ax := [Vector2(fa.x, fa.z), Vector2(fa.z, -fa.x), Vector2(fb.x, fb.z), Vector2(fb.z, -fb.x)]
	var a_f := Vector2(fa.x, fa.z)
	var a_r := Vector2(fa.z, -fa.x)
	var b_f := Vector2(fb.x, fb.z)
	var b_r := Vector2(fb.z, -fb.x)
	for axis: Vector2 in ax:
		var ra := ha.x * absf(a_f.dot(axis)) + ha.y * absf(a_r.dot(axis))
		var rb := hb.x * absf(b_f.dot(axis)) + hb.y * absf(b_r.dot(axis))
		if absf(d.dot(axis)) > ra + rb:
			return false
	return true
