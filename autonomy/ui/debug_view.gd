class_name DebugView
extends MeshInstance3D

## What the stack thinks, drawn into the world (key V):
##   reference path (after the Frenet nudge)          white
##   Frenet candidates / the chosen one               grey / green
##   tracked objects: boxes or circles by class, 2-sigma position ellipses
##   predictions: one polyline per hypothesis, brighter = more likely
##   the binding speed constraint                     a red post on the path

const CLASS_COLORS := {vehicle = Color(0.3, 0.6, 1.0), pedestrian = Color(1.0, 0.8, 0.2),
		obstacle = Color(1.0, 0.45, 0.1), unknown = Color(0.8, 0.3, 1.0)}

var ego: VehicleBody3D

var _mesh := ImmediateMesh.new()
var _mat: StandardMaterial3D


func _ready() -> void:
	mesh = _mesh
	top_level = true
	cast_shadow = GeometryInstance3D.SHADOW_CASTING_SETTING_OFF
	_mat = StandardMaterial3D.new()
	_mat.shading_mode = BaseMaterial3D.SHADING_MODE_UNSHADED
	_mat.vertex_color_use_as_albedo = true
	_mat.transparency = BaseMaterial3D.TRANSPARENCY_ALPHA
	_mat.no_depth_test = true
	visible = false


func _process(_delta: float) -> void:
	if not visible or ego == null or not is_instance_valid(ego):
		return
	global_transform = Transform3D.IDENTITY
	_mesh.clear_surfaces()
	var ap: Autopilot = ego.autopilot
	_mesh.surface_begin(Mesh.PRIMITIVE_LINES, _mat)
	var y := 0.25
	if ap.path:
		_polyline(ap.path.pts, Color(1, 1, 1, 0.8), y)
		for c in ap.frenet.candidates:
			_polyline(c.pts, Color(0.2, 1.0, 0.4, 0.95) if c.chosen else Color(0.7, 0.7, 0.7, 0.25), y + 0.05)
		var b := ap.behaviour
		if not b.lead.is_empty() or b.target_speed < 1.0:
			var dist := 0.0
			for ev in ap.path.events:
				if ev.kind == "goal":
					dist = ev.s
			var at := ap.path.point_at(maxf(dist, 0.0))
			if not b.lead.is_empty():
				at = b.lead.pos
			_line(at + Vector3.UP * 0.2, at + Vector3.UP * 3.0, Color(1, 0.2, 0.2))
	for id in ap.perception.objects:
		var o: Dictionary = ap.perception.objects[id]
		var col: Color = CLASS_COLORS.get(o.cls, Color.WHITE)
		if o.get("stalled", false):
			col = Color(1, 0.1, 0.1)
		if o.cls == "vehicle" and o.get("length", 0.0) > 0.0:
			_box(o.pos, o.get("heading", 0.0), o.length, o.width, col, y)
		else:
			_circle(o.pos, 0.4, col, y)
		if o.has("cov"):
			_ellipse(o.pos, o.cov, Color(col, 0.6), y)
		for h in ap.prediction.of(id):
			_polyline(h.pts, Color(col, clampf(0.25 + h.prob, 0.25, 1.0)), y + 0.1)
	_mesh.surface_add_vertex(Vector3.ZERO) # a surface needs at least one line
	_mesh.surface_add_vertex(Vector3.ZERO)
	_mesh.surface_end()


func _line(a: Vector3, b: Vector3, c: Color) -> void:
	_mesh.surface_set_color(c)
	_mesh.surface_add_vertex(a)
	_mesh.surface_set_color(c)
	_mesh.surface_add_vertex(b)


func _polyline(pts: PackedVector3Array, c: Color, y: float) -> void:
	for i in range(1, pts.size()):
		_line(Vector3(pts[i - 1].x, y, pts[i - 1].z), Vector3(pts[i].x, y, pts[i].z), c)


func _box(center: Vector3, heading: float, length: float, width: float, c: Color, y: float) -> void:
	var e1 := Vector3(cos(heading), 0, sin(heading)) * length / 2.0
	var e2 := Vector3(-sin(heading), 0, cos(heading)) * width / 2.0
	var p := Vector3(center.x, y, center.z)
	var corners := [p + e1 + e2, p + e1 - e2, p - e1 - e2, p - e1 + e2]
	for i in 4:
		_line(corners[i], corners[(i + 1) % 4], c)


func _circle(center: Vector3, r: float, c: Color, y: float) -> void:
	var p := Vector3(center.x, y, center.z)
	for i in 12:
		var a := TAU * i / 12.0
		var b := TAU * (i + 1) / 12.0
		_line(p + Vector3(cos(a), 0, sin(a)) * r, p + Vector3(cos(b), 0, sin(b)) * r, c)


## 2-sigma ellipse of a 2x2 (x, z) covariance.
func _ellipse(center: Vector3, cov: Array, c: Color, y: float) -> void:
	var a: float = cov[0][0]
	var b: float = cov[0][1]
	var d: float = cov[1][1]
	var tr := a + d
	var det := a * d - b * b
	var disc := sqrt(maxf(tr * tr / 4.0 - det, 0.0))
	var l1 := maxf(tr / 2.0 + disc, 1e-6)
	var l2 := maxf(tr / 2.0 - disc, 1e-6)
	var ang := 0.5 * atan2(2.0 * b, a - d)
	var r1 := 2.0 * sqrt(l1)
	var r2 := 2.0 * sqrt(l2)
	var p := Vector3(center.x, y, center.z)
	var prev := Vector3.ZERO
	for i in 17:
		var t := TAU * i / 16.0
		var q := Vector2(r1 * cos(t), r2 * sin(t)).rotated(ang)
		var pt := p + Vector3(q.x, 0, q.y)
		if i > 0:
			_line(prev, pt, c)
		prev = pt
