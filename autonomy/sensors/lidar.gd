class_name Lidar
extends Node3D

## A planar lidar: a fan of ray queries. Each physics frame the
## beams are cast and the returns are stored in `hits`. The class of each return
## comes from the collision layer it hit (vehicles, pedestrians, obstacles,
## buildings): a ground-truth stand-in for a point-cloud segmentation network.

const CLASS_BY_LAYER := {2: "vehicle", 4: "pedestrian", 8: "obstacle", 16: "building"}

@export var beams := 48
## Horizontal field of view in degrees, centred on local +Z (the car's nose).
## 360 gives an evenly spaced full sweep.
@export var fov_deg := 120.0
@export var max_range := 60.0
## Layers 2-5: vehicles, pedestrians, obstacles, buildings.
@export_flags_3d_physics var mask := 2 | 4 | 8 | 16
@export var show_debug := false: set = set_show_debug
## Shift the fan by half a beam spacing every other scan, like a spinning
## lidar's interleaved firing: twice the angular resolution over two frames.
@export var interleave := true
@export_group("Noise")
## Gaussian range noise (m, 1 sigma) and bearing noise (degrees).
@export var range_noise := 0.03
@export var angle_noise_deg := 0.08
## Chance a beam returns nothing although it hit something.
@export_range(0.0, 1.0) var dropout := 0.01
## Chance per beam and scan of a spurious return (dust, spray) somewhere
## along the beam; ghosts carry the class "unknown" and no body.
@export_range(0.0, 1.0) var ghost_rate := 0.002

## Returns of the last scan: Array of {point, collider, cls, distance}.
var hits: Array = []

## Own random stream, so sensor noise never shifts the world's (NPC, pedestrian) randomness.
var rng := RandomNumberGenerator.new()
var _query := PhysicsRayQueryParameters3D.new()
var _ends := PackedVector3Array() # each beam's far end this scan
var _hit := PackedByteArray() # 1 if the beam hit something
var _angles := PackedFloat32Array()
var _step := 0.0
var _scans := 0
var _viz: MeshInstance3D
var _mesh: ImmediateMesh
var _mat_hit: StandardMaterial3D
var _mat_miss: StandardMaterial3D


func _ready() -> void:
	var body := _owner_body()
	for i in beams:
		var a: float
		if fov_deg >= 359.0:
			a = TAU * i / beams
		else:
			a = deg_to_rad(-fov_deg / 2.0 + fov_deg * i / maxf(beams - 1, 1))
		_angles.append(a)
	_query.collision_mask = mask
	if body:
		_query.exclude = [body.get_rid()]
	_step = TAU / beams if fov_deg >= 359.0 else deg_to_rad(fov_deg) / maxf(beams - 1, 1)
	_ends.resize(beams)
	_hit.resize(beams)
	set_show_debug(show_debug)


## Cast every beam now and refresh `hits`. One direct ray query per beam
## (no RayCast3D nodes).
func scan() -> void:
	hits.clear()
	_scans += 1
	var shift := _step * 0.5 * (_scans % 2) if interleave else 0.0
	var xf := global_transform
	var origin := xf.origin
	var space := get_world_3d().direct_space_state
	_query.from = origin
	for i in _angles.size():
		var a := _angles[i] + shift
		var far := xf * (Vector3(sin(a), 0.0, cos(a)) * max_range)
		_ends[i] = far
		if ghost_rate > 0.0 and rng.randf() < ghost_rate:
			var g := origin.lerp(far, rng.randf_range(0.05, 0.6))
			hits.append({point = g, collider = null, cls = "unknown", distance = g.distance_to(origin)})
		_query.to = far
		var res := space.intersect_ray(_query)
		_hit[i] = 0 if res.is_empty() else 1
		if res.is_empty() or (dropout > 0.0 and rng.randf() < dropout):
			continue
		var collider: Object = res.collider
		if collider == null:
			continue
		var p: Vector3 = res.position
		if range_noise > 0.0 or angle_noise_deg > 0.0:
			var d := p - origin
			var r := d.length()
			d = d.rotated(Vector3.UP, deg_to_rad(rng.randfn(0.0, angle_noise_deg))) * ((r + rng.randfn(0.0, range_noise)) / maxf(r, 0.01))
			p = origin + d
		hits.append({point = p, collider = collider, cls = classify(collider),
				distance = p.distance_to(origin)})
	if _viz and _viz.visible:
		_draw()


static func classify(collider: Object) -> String:
	if not collider is CollisionObject3D:
		return "unknown"
	var layer: int = collider.collision_layer
	# Parked cars sit on both the vehicle and obstacle layers: static wins.
	for bit in [4, 8, 2, 16]:
		if layer & bit:
			return CLASS_BY_LAYER[bit]
	return "unknown"


func set_show_debug(value: bool) -> void:
	show_debug = value
	if not is_inside_tree():
		return
	if value and _viz == null:
		_mesh = ImmediateMesh.new()
		_viz = MeshInstance3D.new()
		_viz.mesh = _mesh
		_viz.cast_shadow = GeometryInstance3D.SHADOW_CASTING_SETTING_OFF
		_viz.top_level = true
		_mat_hit = _line_material(Color(1.0, 0.25, 0.15))
		_mat_miss = _line_material(Color(0.2, 0.9, 1.0, 0.25))
		add_child(_viz)
	if _viz:
		_viz.visible = value


func _draw() -> void:
	_viz.global_transform = Transform3D.IDENTITY
	_mesh.clear_surfaces()
	var origin := global_position
	var hit_set := {}
	for h in hits:
		hit_set[h.point] = true
	_mesh.surface_begin(Mesh.PRIMITIVE_LINES, _mat_miss)
	for i in _ends.size():
		if not _hit[i]:
			_mesh.surface_add_vertex(origin)
			_mesh.surface_add_vertex(_ends[i])
	_mesh.surface_add_vertex(origin) # a surface needs at least one line
	_mesh.surface_add_vertex(origin)
	_mesh.surface_end()
	if hits.is_empty():
		return
	_mesh.surface_begin(Mesh.PRIMITIVE_LINES, _mat_hit)
	for h in hits:
		_mesh.surface_add_vertex(origin)
		_mesh.surface_add_vertex(h.point)
		# small cross at the return
		_mesh.surface_add_vertex(h.point + Vector3(0.3, 0, 0))
		_mesh.surface_add_vertex(h.point - Vector3(0.3, 0, 0))
		_mesh.surface_add_vertex(h.point + Vector3(0, 0, 0.3))
		_mesh.surface_add_vertex(h.point - Vector3(0, 0, 0.3))
	_mesh.surface_end()


func _line_material(color: Color) -> StandardMaterial3D:
	var m := StandardMaterial3D.new()
	m.shading_mode = BaseMaterial3D.SHADING_MODE_UNSHADED
	m.albedo_color = color
	if color.a < 1.0:
		m.transparency = BaseMaterial3D.TRANSPARENCY_ALPHA
	m.no_depth_test = false
	return m


func _owner_body() -> CollisionObject3D:
	var n := get_parent()
	while n:
		if n is CollisionObject3D:
			return n
		n = n.get_parent()
	return null
