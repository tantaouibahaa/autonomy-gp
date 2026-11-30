class_name CarLook
extends RefCounted

## Real materials for the Kenney car models (see car_paint.gdshader, which
## classifies surfaces by atlas swatch, measured over all models): one
## shared shader material per colour atlas, and a realistic paint colour per
## car, set as instance uniforms so every car still batches. Looks only: the
## colour comes from a hash of `key`, never from the world's random stream.

const SHADER := preload("res://city/car_paint.gdshader")
## Real-world car colour shares (roughly): white, black, grey, silver, blue,
## red, dark green, beige.
const PALETTE := [
	[Color(0.86, 0.87, 0.88), 25], [Color(0.035, 0.037, 0.04), 20], [Color(0.32, 0.33, 0.35), 18],
	[Color(0.62, 0.63, 0.65), 15], [Color(0.07, 0.14, 0.32), 9], [Color(0.55, 0.05, 0.05), 8],
	[Color(0.08, 0.2, 0.13), 3], [Color(0.62, 0.55, 0.42), 2],
]
## Models whose colour is their livery.
const KEEP := ["taxi", "police", "delivery"]

static var _materials := {}


## Apply to every mesh under `model`; `kind` is the model's file name.
static func apply(model: Node3D, kind: String, key: int) -> void:
	if DisplayServer.get_name() == "headless":
		return
	var paint := _pick(key)
	var keep := kind in KEEP
	for mi: MeshInstance3D in model.find_children("*", "MeshInstance3D", true, false):
		if mi.mesh == null or mi.mesh.get_surface_count() == 0:
			continue
		var src := mi.mesh.surface_get_material(0) as BaseMaterial3D
		if src == null or src.albedo_texture == null:
			continue
		var tex := src.albedo_texture
		if not _materials.has(tex):
			var m := ShaderMaterial.new()
			m.shader = SHADER
			m.set_shader_parameter("atlas", tex)
			_materials[tex] = m
		mi.material_override = _materials[tex]
		mi.set_instance_shader_parameter("paint", Vector3(paint.r, paint.g, paint.b))
		mi.set_instance_shader_parameter("repaint", 0.0 if keep else 1.0)
		mi.set_instance_shader_parameter("wheel", 1.0 if kind.begins_with("wheel") or String(mi.name).begins_with("wheel") else 0.0)


## A specific paint colour (e.g. the ego car's).
static func repaint(model: Node3D, c: Color) -> void:
	for mi: MeshInstance3D in model.find_children("*", "MeshInstance3D", true, false):
		if mi.material_override is ShaderMaterial:
			mi.set_instance_shader_parameter("paint", Vector3(c.r, c.g, c.b))
			mi.set_instance_shader_parameter("repaint", 1.0)


## Brake lights on or off for every mesh under `model`.
static func set_brake(model: Node3D, on: bool) -> void:
	for mi: MeshInstance3D in model.find_children("*", "MeshInstance3D", true, false):
		if mi.material_override is ShaderMaterial:
			mi.set_instance_shader_parameter("brake_light", 1.0 if on else 0.0)


static func _pick(key: int) -> Color:
	var rng := RandomNumberGenerator.new()
	rng.seed = key
	var total := 0
	for p in PALETTE:
		total += p[1]
	var r := rng.randi_range(0, total - 1)
	for p in PALETTE:
		r -= p[1]
		if r < 0:
			var c: Color = p[0]
			# A touch of variation (fading, different shades of the same colour).
			return c * rng.randf_range(0.92, 1.06)
	return PALETTE[0][0]
