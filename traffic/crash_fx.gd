class_name CrashFx
extends Node3D

## What a crash looks and sounds like: a burst of sparks, a few bits of
## debris bouncing off the road, a lingering plume of steam and dust from the
## crumpled front, and a crunch. No fireballs: cars almost never explode.
## Looks only: never spawned in headless runs, and every random number comes
## from a local generator, so seeded simulations are unchanged.

const SOUND := "res://assets/sfx/crash_%d.ogg"
const LIFETIME := 14.0

var _rng := RandomNumberGenerator.new()
var _t := 0.0


## Compile the effect shaders up front (far below the map, for a few
## frames), so the first real crash doesn't hitch.
static func prewarm(world: Node3D) -> void:
	var holder := Node3D.new()
	world.add_child(holder)
	holder.global_position = Vector3(0, -500, 0)
	var fx := CrashFx.new()
	holder.add_child(fx)
	fx._sparks_only = true
	fx._build(0.5)
	world.get_tree().create_timer(1.0).timeout.connect(holder.queue_free)


var _sparks_only := false


## Spawn the effects at `body` (they follow it while it slides); `energy` is
## the closing speed, m/s.
static func spawn(body: Node3D, energy: float) -> void:
	var fx := CrashFx.new()
	fx._rng.seed = hash([body.get_instance_id(), energy])
	body.add_child(fx)
	fx.position = Vector3(0.0, 0.7, 0.0)
	fx._build(clampf(energy / 15.0, 0.2, 1.5))
	var cam := body.get_viewport().get_camera_3d()
	if cam and cam.has_method("shake") and cam.global_position.distance_to(body.global_position) < 40.0:
		cam.shake(clampf(energy / 20.0, 0.1, 0.8))


func _build(k: float) -> void:
	add_child(_sparks(k))
	add_child(_smoke(k))
	if _sparks_only:
		return
	for i in int(3 + 5 * k):
		_debris(k)
	var stream: AudioStream = null
	var path := SOUND % (_rng.randi() % 3)
	if ResourceLoader.exists(path):
		stream = load(path)
	if stream:
		var a := AudioStreamPlayer3D.new()
		a.stream = stream
		a.volume_db = linear_to_db(clampf(k, 0.3, 1.0))
		a.unit_size = 12.0
		a.pitch_scale = _rng.randf_range(0.85, 1.1)
		add_child(a)
		a.play()


func _process(delta: float) -> void:
	_t += delta
	if _t > LIFETIME:
		queue_free()


func _sparks(k: float) -> GPUParticles3D:
	var p := GPUParticles3D.new()
	p.amount = int(60 + 120 * k)
	p.one_shot = true
	p.explosiveness = 0.95
	p.lifetime = 0.7
	p.use_fixed_seed = true
	p.seed = _rng.randi()
	var m := ParticleProcessMaterial.new()
	m.direction = Vector3(0, 0.6, 0)
	m.spread = 80.0
	m.initial_velocity_min = 3.0
	m.initial_velocity_max = 9.0 * k + 3.0
	m.gravity = Vector3(0, -9.8, 0)
	m.scale_min = 0.6
	m.scale_max = 1.2
	var ramp := Gradient.new()
	ramp.set_color(0, Color(1.0, 0.9, 0.6, 1.0))
	ramp.set_color(1, Color(1.0, 0.35, 0.05, 0.0))
	var gt := GradientTexture1D.new()
	gt.gradient = ramp
	m.color_ramp = gt
	p.process_material = m
	var mesh := QuadMesh.new()
	mesh.size = Vector2(0.03, 0.18)
	var mat := StandardMaterial3D.new()
	mat.shading_mode = BaseMaterial3D.SHADING_MODE_UNSHADED
	mat.vertex_color_use_as_albedo = true
	mat.transparency = BaseMaterial3D.TRANSPARENCY_ALPHA
	mat.billboard_mode = BaseMaterial3D.BILLBOARD_PARTICLES
	mat.emission_enabled = true
	mat.emission = Color(1.0, 0.6, 0.2)
	mat.emission_energy_multiplier = 4.0
	mesh.material = mat
	p.draw_pass_1 = mesh
	p.emitting = true
	return p


func _smoke(k: float) -> GPUParticles3D:
	var p := GPUParticles3D.new()
	p.amount = int(24 + 30 * k)
	p.lifetime = 4.0
	p.use_fixed_seed = true
	p.seed = _rng.randi()
	var m := ParticleProcessMaterial.new()
	m.direction = Vector3(0, 1, 0)
	m.spread = 25.0
	m.initial_velocity_min = 0.4
	m.initial_velocity_max = 1.2
	m.gravity = Vector3(0.3, 0.6, 0.1)
	m.damping_min = 0.5
	m.damping_max = 1.0
	m.scale_min = 1.0
	m.scale_max = 2.2
	var curve := Curve.new()
	curve.add_point(Vector2(0, 0.3))
	curve.add_point(Vector2(1, 1.6))
	var ct := CurveTexture.new()
	ct.curve = curve
	m.scale_curve = ct
	var ramp := Gradient.new()
	ramp.set_color(0, Color(0.75, 0.74, 0.72, 0.0))
	ramp.add_point(0.15, Color(0.72, 0.71, 0.7, 0.35 * clampf(k, 0.4, 1.0)))
	ramp.set_color(1, Color(0.6, 0.6, 0.6, 0.0))
	var gt := GradientTexture1D.new()
	gt.gradient = ramp
	m.color_ramp = gt
	p.process_material = m
	var mesh := QuadMesh.new()
	mesh.size = Vector2(1.0, 1.0)
	var mat := StandardMaterial3D.new()
	mat.shading_mode = BaseMaterial3D.SHADING_MODE_UNSHADED
	mat.vertex_color_use_as_albedo = true
	mat.transparency = BaseMaterial3D.TRANSPARENCY_ALPHA
	mat.billboard_mode = BaseMaterial3D.BILLBOARD_PARTICLES
	mat.albedo_texture = _puff()
	mesh.material = mat
	p.draw_pass_1 = mesh
	p.emitting = true
	# The plume thins out after a while.
	var ref: WeakRef = weakref(p)
	get_tree().create_timer(LIFETIME - 4.0).timeout.connect(func():
		var node: Object = ref.get_ref()
		if node:
			node.emitting = false)
	return p


## Soft round puff texture, made once.
static var _puff_tex: Texture2D
static func _puff() -> Texture2D:
	if _puff_tex == null:
		var g := Gradient.new()
		g.set_color(0, Color(1, 1, 1, 1))
		g.set_color(1, Color(1, 1, 1, 0))
		var t := GradientTexture2D.new()
		t.gradient = g
		t.fill = GradientTexture2D.FILL_RADIAL
		t.fill_from = Vector2(0.5, 0.5)
		t.fill_to = Vector2(1.0, 0.5)
		t.width = 64
		t.height = 64
		_puff_tex = t
	return _puff_tex


## A chip of bumper or glass: a small rigid body (world collisions only, so
## it never pushes cars or shows up on the lidar), gone after a while.
func _debris(k: float) -> void:
	var b := RigidBody3D.new()
	b.collision_layer = 0
	b.collision_mask = 1
	b.mass = 2.0
	var cs := CollisionShape3D.new()
	var shape := BoxShape3D.new()
	var size := Vector3(_rng.randf_range(0.08, 0.3), _rng.randf_range(0.02, 0.06), _rng.randf_range(0.08, 0.25))
	shape.size = size
	cs.shape = shape
	b.add_child(cs)
	var mi := MeshInstance3D.new()
	var mesh := BoxMesh.new()
	mesh.size = size
	var mat := StandardMaterial3D.new()
	mat.albedo_color = [Color(0.08, 0.08, 0.09), Color(0.75, 0.8, 0.85, 0.6), Color(0.5, 0.5, 0.52)][_rng.randi() % 3]
	if mat.albedo_color.a < 1.0:
		mat.transparency = BaseMaterial3D.TRANSPARENCY_ALPHA
		mat.metallic = 0.3
		mat.roughness = 0.1
	mesh.material = mat
	mi.mesh = mesh
	mi.cast_shadow = GeometryInstance3D.SHADOW_CASTING_SETTING_OFF
	b.add_child(mi)
	var world := get_tree().current_scene
	world.add_child(b)
	b.global_position = global_position + Vector3(_rng.randf_range(-0.8, 0.8), 0.2, _rng.randf_range(-0.8, 0.8))
	b.linear_velocity = Vector3(_rng.randf_range(-1, 1), _rng.randf_range(0.5, 1.5), _rng.randf_range(-1, 1)) * (2.0 + 4.0 * k)
	b.angular_velocity = Vector3(_rng.randf_range(-8, 8), _rng.randf_range(-8, 8), _rng.randf_range(-8, 8))
	world.get_tree().create_timer(LIFETIME + _rng.randf_range(0, 6)).timeout.connect(b.queue_free)
