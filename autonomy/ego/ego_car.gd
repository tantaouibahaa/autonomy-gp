extends VehicleBody3D

## The ego car: a VehicleBody3D driven either by the keyboard or by the
## Autopilot child node. Press T to switch between the two.
##
## The autopilot asks for an acceleration in m/s^2; this script maps it to
## engine force or brake using the car's measured response
## (tools/calibrate_ego.gd: 1500 kg, about 840 units of engine force per
## m/s^2, and a brake curve that is far from linear). Aerodynamic drag and
## rolling resistance act on the car all the time and the engine force
## makes up for them, so the autopilot's request is what the car does.

signal mode_changed(autonomous: bool)
signal collided(body: Node)

@export var max_engine_force := 6000.0
@export var max_brake := 60.0
@export var max_steer := 0.6
@export var steer_rate := 2.0
## Engine force per m/s^2 of acceleration (measured).
@export var force_per_accel := 840.0
## Measured deceleration (m/s^2) at brake values 0, 5, 10, 20, 40.
const BRAKE_CURVE := [[0.0, 0.0], [2.56, 5.0], [3.3, 10.0], [4.78, 20.0], [7.73, 40.0], [10.6, 60.0]]
## Drag: 0.5 * air density * Cd * frontal area; rolling resistance coefficient.
const DRAG := 0.5 * 1.2 * 0.31 * 2.2
const ROLLING := 0.012
@export var autonomous := true: set = set_autonomous

var _brake_lit := false
@onready var autopilot: Autopilot = $Autopilot
@onready var perception: Perception = $Perception
@onready var front_lidar: Lidar = $FrontLidar
@onready var surround_lidar: Lidar = $SurroundLidar


func _ready() -> void:
	body_entered.connect(func(b): collided.emit(b))
	for c in get_children():
		if c is VehicleWheel3D:
			_wheels.append(c)
	# The body model has its own (static) wheels; the VehicleWheel3Ds carry
	# the ones that turn and steer.
	for n in $Model.find_children("wheel*", "Node3D", true, false):
		n.visible = false
	_add_blinkers()
	CarLook.apply($Model, "sedan-sports", 3)
	CarLook.repaint($Model, Color(0.78, 0.79, 0.8)) # silver: the test car
	for w in find_children("WheelModel", "Node3D", true, false):
		CarLook.apply(w, "wheel", 3)


func set_autonomous(value: bool) -> void:
	autonomous = value
	mode_changed.emit(value)


func speed() -> float:
	return linear_velocity.dot(global_basis.z)


## Brake with a front bias, like a real car: braking shifts weight forward,
## and equal braking locks the unloaded rear wheels first and slides the car.
const FRONT_BIAS := 0.65


func _set_brake(b: float) -> void:
	brake = b
	for w in _wheels:
		w.brake = b * (2.0 * FRONT_BIAS if w.use_as_steering else 2.0 * (1.0 - FRONT_BIAS))


var _wheels: Array[VehicleWheel3D] = []


## Drag plus rolling resistance at speed `v`, newtons.
func resistance(v: float) -> float:
	return DRAG * v * v + ROLLING * mass * 9.81 if absf(v) > 0.1 else 0.0


## Brake value for a deceleration (m/s^2), from the measured curve.
static func brake_for(decel: float) -> float:
	for i in range(1, BRAKE_CURVE.size()):
		var lo: Array = BRAKE_CURVE[i - 1]
		var hi: Array = BRAKE_CURVE[i]
		if decel <= hi[0]:
			return lerpf(lo[1], hi[1], (decel - lo[0]) / (hi[0] - lo[0]))
	return BRAKE_CURVE[-1][1]


func _physics_process(delta: float) -> void:
	var t0 := Prof.begin()
	autopilot.step(delta)
	Prof.end("ego.total", t0)
	var v := speed()
	var res := resistance(v)
	if absf(v) > 0.1:
		apply_central_force(-global_basis.z * signf(v) * res)
	var braking := (autopilot.accel if autonomous else -brake) < -1.0
	if braking != _brake_lit:
		_brake_lit = braking
		CarLook.set_brake($Model, braking)
	if autonomous:
		var a := autopilot.accel
		var drag_decel := res / mass
		if a >= -drag_decel:
			# Drive: the engine covers the request plus what drag takes away.
			engine_force = minf((a + drag_decel) * force_per_accel, max_engine_force)
			_set_brake(0.0)
		else:
			engine_force = 0.0
			_set_brake(minf(brake_for(-a - drag_decel), max_brake))
		steering = move_toward(steering, autopilot.steer, steer_rate * delta)
	else:
		var throttle := Input.get_axis("ui_down", "ui_up")
		if Input.is_key_pressed(KEY_W):
			throttle = 1.0
		elif Input.is_key_pressed(KEY_S):
			throttle = -1.0
		var turn := Input.get_axis("ui_right", "ui_left")
		if Input.is_key_pressed(KEY_A):
			turn = 1.0
		elif Input.is_key_pressed(KEY_D):
			turn = -1.0
		# Ease off the steering at speed so the car stays planted.
		var limit := max_steer / (1.0 + absf(speed()) / 12.0)
		steering = move_toward(steering, turn * limit, steer_rate * delta)
		engine_force = throttle * max_engine_force * 0.6
		brake = max_brake * 0.7 if Input.is_key_pressed(KEY_SPACE) else 0.0


# --- turn signals and hazards (looks only) ------------------------------------------

var _blinkers := {} # "left"/"right" -> Array[MeshInstance3D]


func _add_blinkers() -> void:
	if DisplayServer.get_name() == "headless":
		return
	var mat := StandardMaterial3D.new()
	mat.albedo_color = Color(1.0, 0.55, 0.05)
	mat.emission_enabled = true
	mat.emission = Color(1.0, 0.5, 0.0)
	mat.emission_energy_multiplier = 6.0
	var mesh := BoxMesh.new()
	mesh.size = Vector3(0.2, 0.1, 0.06)
	mesh.material = mat
	for side in ["left", "right"]:
		var x := 0.78 if side == "left" else -0.78
		_blinkers[side] = []
		for z in [1.98, -1.98]:
			var mi := MeshInstance3D.new()
			mi.mesh = mesh
			mi.position = Vector3(x, 0.78, z)
			mi.cast_shadow = GeometryInstance3D.SHADOW_CASTING_SETTING_OFF
			mi.visible = false
			add_child(mi)
			_blinkers[side].append(mi)


func _process(_delta: float) -> void:
	if _blinkers.is_empty():
		return
	var on := fmod(Time.get_ticks_msec() / 1000.0, 0.8) < 0.4
	var hazards: bool = autopilot.supervisor.hazards
	for side in _blinkers:
		var lit: bool = on and (hazards or autopilot.indicator == side)
		for mi: MeshInstance3D in _blinkers[side]:
			mi.visible = lit
