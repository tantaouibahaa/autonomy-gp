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
	env.tonemap_exposure = 1.05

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
