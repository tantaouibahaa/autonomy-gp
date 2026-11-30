class_name ChaseCamera
extends Camera3D

## Follows the ego car. C cycles: chase, high chase, top-down.

const VIEWS := [
	{back = 9.0, up = 3.6, look = 6.0},
	{back = 18.0, up = 11.0, look = 10.0},
	{back = 0.5, up = 55.0, look = 0.0},
]

var target: Node3D
var view := 0
var _shake := 0.0
var _shake_rng := RandomNumberGenerator.new()


## A jolt (a crash nearby): `amount` 0..1, decays in about half a second.
func shake(amount: float) -> void:
	_shake = maxf(_shake, amount)


func cycle() -> void:
	view = (view + 1) % VIEWS.size()


func _ready() -> void:
	# Moved every rendered frame from the target's interpolated pose, so the
	# view stays smooth whatever the frame rate.
	physics_interpolation_mode = Node.PHYSICS_INTERPOLATION_MODE_OFF


func _process(delta: float) -> void:
	if target == null or not is_instance_valid(target):
		return
	var v: Dictionary = VIEWS[view]
	var txf := target.get_global_transform_interpolated()
	var fwd := txf.basis.z
	fwd.y = 0
	fwd = fwd.normalized()
	var want: Vector3 = txf.origin - fwd * v.back + Vector3.UP * v.up
	var k := clampf(delta * 4.0, 0.0, 1.0)
	global_position = global_position.lerp(want, k) if global_position.distance_to(want) < 40.0 else want
	var look: Vector3 = txf.origin + fwd * v.look + Vector3.UP * 0.8
	if view == 2:
		look_at(look, fwd)
	else:
		look_at(look, Vector3.UP)
	if _shake > 0.001:
		rotate_object_local(Vector3.RIGHT, _shake_rng.randf_range(-1, 1) * _shake * 0.03)
		rotate_object_local(Vector3.UP, _shake_rng.randf_range(-1, 1) * _shake * 0.03)
		_shake = move_toward(_shake, 0.0, delta * 1.6)
