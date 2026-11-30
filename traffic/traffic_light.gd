@tool
extends Node3D

## A traffic signal on a pole, built from primitive meshes. The car signal
## faces local +Z (towards the cars it controls); the pedestrian WALK lamp
## faces local -X (across the road). TrafficLightController sets the state.

enum Light { RED, YELLOW, GREEN }

const LAMP_COLORS := [Color(1, 0.12, 0.08), Color(1, 0.7, 0.05), Color(0.1, 1, 0.35)]

@export var state: Light = Light.RED: set = set_state
@export var walk := false: set = set_walk
@export var pole_height := 4.2

var _lamps: Array[MeshInstance3D] = []
var _walk_lamp: MeshInstance3D

## Meshes and materials shared by every signal in the city (a lamp switches
## between shared "on" and "off" materials), so the renderer can batch them.
static var _shared := {}


func _ready() -> void:
	add_to_group("traffic_lights")
	_build()
	set_state(state)
	set_walk(walk)


func set_state(value: Light) -> void:
	state = value
	for i in _lamps.size():
		_lamps[i].material_override = _lamp_material(i, i == state)


func set_walk(value: bool) -> void:
	walk = value
	if _walk_lamp:
		_walk_lamp.material_override = _lamp_material(3 if walk else 4, true)


static func _lamp_material(index: int, on: bool) -> StandardMaterial3D:
	var key := "lamp_%d_%s" % [index, on]
	if not _shared.has(key):
		var color: Color = (LAMP_COLORS + [Color(0.9, 0.95, 1), Color(1, 0.35, 0.05)])[index]
		var mat := StandardMaterial3D.new()
		mat.albedo_color = color if on else color.darkened(0.85)
		mat.emission_enabled = on
		mat.emission = color
		mat.emission_energy_multiplier = 3.0
		_shared[key] = mat
	return _shared[key]


func _mesh(key: String, make: Callable) -> Mesh:
	if not _shared.has(key):
		_shared[key] = make.call()
	return _shared[key]


func _build() -> void:
	var dark: StandardMaterial3D = _shared.get("dark")
	if dark == null:
		dark = StandardMaterial3D.new()
		dark.albedo_color = Color(0.12, 0.12, 0.13)
		dark.roughness = 0.6
		_shared["dark"] = dark
	var h := pole_height
	_add_mesh(_mesh("pole_%.2f" % h, func():
		var pole := CylinderMesh.new()
		pole.top_radius = 0.07
		pole.bottom_radius = 0.09
		pole.height = h
		pole.material = dark
		return pole), Vector3(0, h / 2, 0))
	_add_mesh(_mesh("housing", func():
		var housing := BoxMesh.new()
		housing.size = Vector3(0.38, 1.1, 0.3)
		housing.material = dark
		return housing), Vector3(0, h - 0.45, 0.16))
	var lamp_mesh := _mesh("lamp", func():
		var lamp := SphereMesh.new()
		lamp.radius = 0.13
		lamp.height = 0.26
		lamp.radial_segments = 16
		lamp.rings = 8
		return lamp)
	for i in 3:
		var mi := _add_mesh(lamp_mesh, Vector3(0, h - 0.1 - i * 0.34, 0.3))
		mi.set_meta("dynamic", true) # switches material: not for batching
		mi.cast_shadow = GeometryInstance3D.SHADOW_CASTING_SETTING_OFF
		_lamps.append(mi)
	_add_mesh(_mesh("ped_box", func():
		var ped_box := BoxMesh.new()
		ped_box.size = Vector3(0.25, 0.3, 0.3)
		ped_box.material = dark
		return ped_box), Vector3(-0.15, 2.4, 0))
	_walk_lamp = _add_mesh(_mesh("ped_lamp", func():
		var ped_lamp := BoxMesh.new()
		ped_lamp.size = Vector3(0.04, 0.2, 0.2)
		return ped_lamp), Vector3(-0.28, 2.4, 0))
	_walk_lamp.set_meta("dynamic", true)
	_walk_lamp.cast_shadow = GeometryInstance3D.SHADOW_CASTING_SETTING_OFF


func _add_mesh(mesh: Mesh, pos: Vector3) -> MeshInstance3D:
	var mi := MeshInstance3D.new()
	mi.mesh = mesh
	mi.position = pos
	add_child(mi) # not owned, so it is rebuilt on load instead of saved
	return mi
