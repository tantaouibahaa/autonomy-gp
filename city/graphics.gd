class_name Graphics
extends RefCounted

## Rendering quality presets (F2 cycles them; the choice is saved). Rendering
## only: nothing here changes physics, sensors or random streams.
##
## The 3D scene is rendered below native resolution and upscaled with
## MetalFX (temporal) on macOS or FSR 2 elsewhere; both also anti-alias.

const PRESETS := ["low", "medium", "high"]
const SETTINGS := "user://graphics.cfg"

const SPEC := {
	low = {scale = 0.5, ssao = false, ssil = false, splits = 2, shadow_dist = 110.0, shadow_res = 2048, glow = true},
	medium = {scale = 0.67, ssao = true, ssil = false, splits = 2, shadow_dist = 150.0, shadow_res = 4096, glow = true},
	high = {scale = 0.85, ssao = true, ssil = true, splits = 4, shadow_dist = 220.0, shadow_res = 4096, glow = true},
}

static var current := ""


static func saved() -> String:
	var cfg := ConfigFile.new()
	if cfg.load(SETTINGS) == OK:
		var p: String = cfg.get_value("graphics", "preset", "medium")
		if p in PRESETS:
			return p
	return "medium"


static func save(preset: String) -> void:
	var cfg := ConfigFile.new()
	cfg.set_value("graphics", "preset", preset)
	cfg.save(SETTINGS)


static func next(preset: String) -> String:
	return PRESETS[(PRESETS.find(preset) + 1) % PRESETS.size()]


static func apply(viewport: Viewport, city: Node, preset: String) -> void:
	if DisplayServer.get_name() == "headless":
		return
	current = preset
	var s: Dictionary = SPEC[preset]
	viewport.scaling_3d_mode = Viewport.SCALING_3D_MODE_METALFX_TEMPORAL if OS.get_name() == "macOS" \
			else Viewport.SCALING_3D_MODE_FSR2
	viewport.scaling_3d_scale = s.scale
	# Temporal upscalers resolve aliasing themselves.
	viewport.msaa_3d = Viewport.MSAA_DISABLED
	viewport.screen_space_aa = Viewport.SCREEN_SPACE_AA_DISABLED
	viewport.use_taa = false
	var we: WorldEnvironment = city.get_node_or_null("WorldEnvironment")
	if we and we.environment:
		var env := we.environment
		env.ssao_enabled = s.ssao
		env.ssil_enabled = s.ssil
		env.glow_enabled = s.glow
	RenderingServer.environment_set_ssao_quality(RenderingServer.ENV_SSAO_QUALITY_MEDIUM, true, 0.5, 2, 50, 300)
	RenderingServer.directional_shadow_atlas_set_size(s.shadow_res, true)
	var sun: DirectionalLight3D = city.get_node_or_null("DirectionalLight3D")
	if sun:
		sun.directional_shadow_mode = [DirectionalLight3D.SHADOW_ORTHOGONAL, DirectionalLight3D.SHADOW_PARALLEL_2_SPLITS,
				DirectionalLight3D.SHADOW_PARALLEL_2_SPLITS, DirectionalLight3D.SHADOW_PARALLEL_4_SPLITS, DirectionalLight3D.SHADOW_PARALLEL_4_SPLITS][s.splits]
		sun.directional_shadow_max_distance = s.shadow_dist
