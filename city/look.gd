class_name CityLook
extends RefCounted

## The city's look, applied at runtime on top of node_3d.tscn: an HDRI sky
## that also lights the scene, a lower afternoon sun with long soft shadows,
## filmic (AgX) tonemapping, ambient occlusion and indirect light, a little
## distance haze, a textured ground, and slightly calmer colors than the
## Kenney kits' pastels. Rendering only: nothing here touches physics, the
## sensors or any random stream, so seeded runs are unchanged.

const SKY_HDR := "res://assets/env/sky_partly_cloudy_2k.hdr"
const GRASS := "res://assets/env/grass_%s.jpg"
const TEX := "res://assets/textures/%s/%s_%s.jpg"
const ROAD_SHADER := preload("res://city/road.gdshader")
const FACADE_SHADER := preload("res://city/facade.gdshader")
const FOLIAGE_SHADER := preload("res://city/foliage.gdshader")
const MARKINGS := "res://addons/road-generator/resources/road_texture.png"


static func apply(city: Node) -> void:
	var we: WorldEnvironment = city.get_node_or_null("WorldEnvironment")
	if we:
		we.environment = _environment()
	var sun: DirectionalLight3D = city.get_node_or_null("DirectionalLight3D")
	if sun:
		_sun(sun)
	var ground: MeshInstance3D = city.get_node_or_null("Ground/Mesh")
	if ground:
		ground.material_override = _grass()
	if DisplayServer.get_name() == "headless":
		return # nothing below changes anything but pixels
	_roads(city)
	_blocks(city)
	_buildings(city)
	_road_paint(city)
	_trees_and_poles(city)


static func _environment() -> Environment:
	var env := Environment.new()
	var sky_mat := PanoramaSkyMaterial.new()
	sky_mat.panorama = load(SKY_HDR)
	sky_mat.energy_multiplier = 1.0
	var sky := Sky.new()
	sky.sky_material = sky_mat
	sky.radiance_size = Sky.RADIANCE_SIZE_256
	env.background_mode = Environment.BG_SKY
	env.sky = sky
	env.ambient_light_source = Environment.AMBIENT_SOURCE_SKY
	env.ambient_light_sky_contribution = 1.0
	env.ambient_light_energy = 0.9
	env.reflected_light_source = Environment.REFLECTION_SOURCE_SKY

	env.tonemap_mode = Environment.TONE_MAPPER_AGX
	env.tonemap_exposure = 1.0

	env.ssao_enabled = true
	env.ssao_radius = 1.6
	env.ssao_intensity = 2.2
	env.ssao_power = 1.6
	env.ssil_enabled = true
	env.ssil_radius = 4.0
	env.ssil_intensity = 0.8

	env.glow_enabled = true
	env.glow_intensity = 0.35
	env.glow_bloom = 0.04
	env.glow_hdr_threshold = 1.2

	# Aerial perspective: far things fade towards the horizon's color.
	env.fog_enabled = true
	env.fog_mode = Environment.FOG_MODE_DEPTH
	env.fog_light_color = Color(0.71, 0.77, 0.84)
	env.fog_depth_begin = 120.0
	env.fog_depth_end = 900.0
	env.fog_depth_curve = 1.4
	env.fog_sky_affect = 0.0
	env.fog_aerial_perspective = 0.6

	# Calm the toy-like pastels down a little.
	env.adjustment_enabled = true
	env.adjustment_saturation = 0.82
	env.adjustment_contrast = 1.06
	env.adjustment_brightness = 1.0
	return env


static func _sun(sun: DirectionalLight3D) -> void:
	# Mid-afternoon: 38 degrees up, from the south-west, slightly warm.
	sun.rotation_degrees = Vector3(-38.0, -135.0, 0.0)
	sun.light_color = Color(1.0, 0.95, 0.86)
	sun.light_energy = 1.25
	sun.light_angular_distance = 0.6 # soft shadow edges
	sun.shadow_enabled = true
	sun.shadow_blur = 1.2
	sun.directional_shadow_mode = DirectionalLight3D.SHADOW_PARALLEL_4_SPLITS
	sun.directional_shadow_max_distance = 220.0
	sun.directional_shadow_blend_splits = true


static func _grass() -> StandardMaterial3D:
	var m := StandardMaterial3D.new()
	m.albedo_texture = load(GRASS % "diff")
	m.albedo_color = Color(0.58, 0.8, 0.42) # the scan is dry grass: push it towards a temperate green
	m.normal_enabled = true
	m.normal_texture = load(GRASS % "nor_gl")
	m.normal_scale = 0.6
	m.roughness_texture = load(GRASS % "rough")
	m.roughness = 1.0
	m.uv1_triplanar = true
	m.uv1_world_triplanar = true
	m.uv1_scale = Vector3.ONE * 0.12 # one tile every ~8 m
	m.texture_filter = BaseMaterial3D.TEXTURE_FILTER_LINEAR_WITH_MIPMAPS_ANISOTROPIC
	return m


static func _tex(id: String, kind: String) -> Texture2D:
	return load(TEX % [id, id, kind])


## Asphalt with worn paint on every road (the addon's own marking texture
## becomes the paint mask).
static func _roads(city: Node) -> void:
	var m := ShaderMaterial.new()
	m.shader = ROAD_SHADER
	m.set_shader_parameter("markings", load(MARKINGS))
	m.set_shader_parameter("asphalt_albedo", _tex("asphalt_02", "diff"))
	m.set_shader_parameter("asphalt_normal", _tex("asphalt_02", "nor_gl"))
	m.set_shader_parameter("asphalt_rough", _tex("asphalt_02", "rough"))
	for rc in city.find_children("*", "RoadContainer", true, false):
		rc.material_resource = m
	for rm in city.find_children("*", "RoadManager", true, false):
		rm.material_resource = m


## City blocks: concrete paving on the sidewalks, grass on the lawns.
static func _blocks(city: Node) -> void:
	var pave := StandardMaterial3D.new()
	pave.albedo_texture = _tex("concrete_pavement", "diff")
	pave.albedo_color = Color(0.9, 0.89, 0.86)
	pave.normal_enabled = true
	pave.normal_texture = _tex("concrete_pavement", "nor_gl")
	pave.roughness_texture = _tex("concrete_pavement", "rough")
	pave.uv1_triplanar = true
	pave.uv1_world_triplanar = true
	pave.uv1_scale = Vector3.ONE / 2.4
	pave.texture_filter = BaseMaterial3D.TEXTURE_FILTER_LINEAR_WITH_MIPMAPS_ANISOTROPIC
	var grass := _grass()
	for mi: MeshInstance3D in city.find_children("Slab*", "MeshInstance3D", true, false):
		var src := mi.mesh.surface_get_material(0) as StandardMaterial3D if mi.mesh else null
		if src == null:
			continue
		mi.material_override = grass if src.albedo_color.g > src.albedo_color.r + 0.1 else pave


## Kit buildings: facade shader per colour atlas (see facade.gdshader).
static func _buildings(city: Node) -> void:
	var cache := {}
	for mi: MeshInstance3D in city.find_children("*", "MeshInstance3D", true, false):
		if mi.mesh == null or mi.mesh.get_surface_count() == 0:
			continue
		var owner_name := String(mi.get_parent().name) if mi.get_parent() else ""
		if not (owner_name.begins_with("building") or String(mi.name).begins_with("building")):
			continue
		var src := mi.mesh.surface_get_material(0) as BaseMaterial3D
		if src == null or src.albedo_texture == null:
			continue
		if not cache.has(src.albedo_texture):
			var m := ShaderMaterial.new()
			m.shader = FACADE_SHADER
			m.set_shader_parameter("atlas", src.albedo_texture)
			for pair in [["plaster", "painted_plaster_wall"], ["brick", "red_brick_03"], ["concrete", "concrete_wall_008"]]:
				m.set_shader_parameter(pair[0] + "_albedo", _tex(pair[1], "diff"))
				m.set_shader_parameter(pair[0] + "_normal", _tex(pair[1], "nor_gl"))
			cache[src.albedo_texture] = m
		mi.material_override = cache[src.albedo_texture]


## Crosswalks and stop lines: slightly worn white paint, not plastic.
static func _road_paint(city: Node) -> void:
	var paint := StandardMaterial3D.new()
	paint.albedo_color = Color(1.1, 1.1, 1.08)
	paint.roughness = 0.62
	paint.albedo_texture = _tex("asphalt_02", "rough")
	paint.uv1_triplanar = true
	paint.uv1_world_triplanar = true
	paint.uv1_scale = Vector3.ONE / 3.0
	for mi: MeshInstance3D in city.find_children("Stripe*", "MeshInstance3D", true, false):
		mi.material_override = paint
	for mi: MeshInstance3D in city.find_children("StopLine*", "MeshInstance3D", true, false):
		mi.material_override = paint


## Natural foliage on the kit trees; street lights and poles in dark painted metal.
static func _trees_and_poles(city: Node) -> void:
	var foliage := {}
	var metal := StandardMaterial3D.new()
	metal.albedo_color = Color(0.2, 0.21, 0.22)
	metal.metallic = 0.6
	metal.roughness = 0.45
	for mi: MeshInstance3D in city.find_children("*", "MeshInstance3D", true, false):
		var parent_name := String(mi.get_parent().name) if mi.get_parent() else ""
		var name := String(mi.name)
		var is_tree := name.begins_with("tree") or parent_name.begins_with("tree")
		var is_light := name.begins_with("light") or parent_name.begins_with("light") or parent_name.begins_with("StreetLight")
		if not (is_tree or is_light) or mi.mesh == null or mi.mesh.get_surface_count() == 0:
			continue
		if is_light:
			mi.material_override = metal
			continue
		var src := mi.mesh.surface_get_material(0) as BaseMaterial3D
		if src == null or src.albedo_texture == null:
			continue
		if not foliage.has(src.albedo_texture):
			var m := ShaderMaterial.new()
			m.shader = FOLIAGE_SHADER
			m.set_shader_parameter("atlas", src.albedo_texture)
			foliage[src.albedo_texture] = m
		mi.material_override = foliage[src.albedo_texture]
