extends AnimatableBody3D

## A pedestrian walking around the sidewalk rings of pedestrian_spawner.gd.
## Uses crosswalks only while the junction shows WALK. Jaywalkers also cross
## mid-block now and then, without looking.

enum State { WALK, WAIT, CROSS }

## Character models to pick from at random (Quaternius modular men and
## women, CC0). They face +Z and are about 1.86 m tall at scale 1.
@export var models: Array[PackedScene] = []
@export var model_scale := 0.94
@export var speed_range := Vector2(1.1, 1.6)
## Height of the sidewalk top and of the road surface.
@export var sidewalk_height := 0.15
@export var road_height := 0.02

var jaywalker := false
var network: Node
var ring := 0
var s := 0.0
var walk_dir := 1
var state := State.WALK

var _speed := 1.3
var _link := {}
var _cross_t := 0.0
var _wait := 0.0
var _anim: AnimationPlayer
var _yaw := 0.0
var _yaw_set := false

const TURN_RATE := 8.0
const VISIBLE_RANGE := 120.0
const WALK := "Walk"
const RUN := "Run"
const IDLE := "Idle_Neutral"
## Ground speed of each cycle at scale 1, measured from the foot travel.
const WALK_CYCLE_SPEED := 1.32
const RUN_CYCLE_SPEED := 2.6
const RUN_ABOVE := 2.0

var _model_scale := 1.0
var _model: Node3D
var _playing := ""


func _ready() -> void:
	add_to_group("pedestrians")
	_speed = randf_range(speed_range.x, speed_range.y)
	if not models.is_empty():
		var model: Node3D = models.pick_random().instantiate()
		# Looks only: drawn from a local stream, so the world's random
		# sequence (and every seeded run) stays exactly as it was.
		var looks := RandomNumberGenerator.new()
		looks.seed = hash([ring, s, _speed])
		model.scale = Vector3.ONE * model_scale * looks.randf_range(0.93, 1.05)
		_model_scale = model.scale.x
		_model = model
		add_child(model)
		_anim = model.find_child("AnimationPlayer", true, false)
		for anim_name in [WALK, RUN, IDLE]:
			if _anim and _anim.has_animation(anim_name):
				_anim.get_animation(anim_name).loop_mode = Animation.LOOP_LINEAR
		if _anim:
			# Start the cycles out of step, so a crowd doesn't march in sync.
			_anim.play(IDLE)
			_anim.seek(looks.randf() * _anim.current_animation_length, true)
		_setup_lod(model)
	global_position = network.ring_point(ring, s)
	_play(WALK)


## Far away: not drawn (fading out over the last 15 m). Off screen: the
## skeleton stops animating. Looks only.
func _setup_lod(model: Node3D) -> void:
	for mi: GeometryInstance3D in model.find_children("*", "GeometryInstance3D", true, false):
		mi.visibility_range_end = VISIBLE_RANGE
		mi.visibility_range_end_margin = 15.0
		mi.visibility_range_fade_mode = GeometryInstance3D.VISIBILITY_RANGE_FADE_SELF
	var notifier := VisibleOnScreenNotifier3D.new()
	notifier.aabb = AABB(Vector3(-0.5, 0.0, -0.5), Vector3(1.0, 2.0, 1.0))
	add_child(notifier)
	notifier.screen_entered.connect(func(): if _anim: _anim.active = true)
	notifier.screen_exited.connect(func(): if _anim: _anim.active = false)


func _physics_process(delta: float) -> void:
	var t0 := Prof.begin()
	_tick(delta)
	Prof.end("pedestrians", t0)


func _tick(delta: float) -> void:
	match state:
		State.WALK:
			_walk(delta)
		State.WAIT:
			_play(IDLE)
			if _link.kind == "crosswalk":
				if _link.controller.is_walk():
					_start_cross()
			else:
				_wait -= delta
				if _wait <= 0.0:
					_start_cross()
		State.CROSS:
			_cross(delta)
	_turn(delta)


## Face the way we are going. The heading comes from the path, not from
## reading the position back: with sync_to_physics on, global_position still
## holds the old value right after it is set, so that difference was always
## zero and pedestrians kept their spawn rotation (walking sideways or
## backwards). Only the visual model turns: writing the body's basis would
## also write back its stale origin. The capsule is round, so the collider
## doesn't need to turn. Turn smoothly so corners don't snap.
func _turn(delta: float) -> void:
	if _model == null:
		return
	var dir := _heading()
	dir.y = 0.0
	if dir.length_squared() < 1e-6:
		return
	var want := atan2(dir.x, dir.z) # the models face +Z
	if not _yaw_set:
		_yaw = want
		_yaw_set = true
	_yaw = lerp_angle(_yaw, want, clampf(delta * TURN_RATE, 0.0, 1.0))
	_model.basis = Basis(Vector3.UP, _yaw).scaled(Vector3.ONE * _model_scale)


func _heading() -> Vector3:
	match state:
		State.WALK:
			return network.ring_point(ring, fposmod(s + 0.5 * walk_dir, network.ring_length[ring])) - network.ring_point(ring, s)
		State.WAIT, State.CROSS:
			return _link.b - _link.a
	return Vector3.ZERO


func _walk(delta: float) -> void:
	_play(WALK)
	var step := _speed * delta
	var length: float = network.ring_length[ring]
	for link in network.links[ring]:
		var ahead := fposmod((link.s - s) * walk_dir, length)
		if ahead > 0.0 and ahead <= step and _wants(link):
			s = link.s
			_link = link
			_wait = randf_range(0.5, 3.0)
			state = State.WAIT
			global_position = network.ring_point(ring, s)
			return
	s = fposmod(s + step * walk_dir, length)
	global_position = network.ring_point(ring, s)


func _wants(link: Dictionary) -> bool:
	if link.kind == "crosswalk":
		return randf() < network.cross_chance
	return jaywalker and randf() < network.jaywalk_chance


func _start_cross() -> void:
	_cross_t = 0.0
	state = State.CROSS
	_play(WALK)


func _cross(delta: float) -> void:
	var a: Vector3 = _link.a
	var b: Vector3 = _link.b
	var dist := a.distance_to(b)
	_cross_t = minf(_cross_t + _speed * delta / dist, 1.0)
	var pos := a.lerp(b, _cross_t)
	var from_curb := minf(_cross_t, 1.0 - _cross_t) * dist
	pos.y = sidewalk_height if from_curb < 1.6 else road_height
	global_position = pos
	if _cross_t >= 1.0:
		ring = _link.to_ring
		s = _link.to_s
		walk_dir = 1 if randf() < 0.5 else -1
		state = State.WALK


## Walking faster than a brisk walk switches to the run cycle. Either cycle
## is sped up or slowed down to the actual speed, so feet don't slide.
func _play(anim_name: String) -> void:
	if _anim == null or anim_name == _playing:
		return
	_playing = anim_name
	if anim_name == WALK and _speed > RUN_ABOVE:
		anim_name = RUN
	if not _anim.has_animation(anim_name):
		return
	if _anim.current_animation != anim_name:
		_anim.play(anim_name, 0.25)
	match anim_name:
		WALK:
			_anim.speed_scale = _speed / (WALK_CYCLE_SPEED * _model_scale)
		RUN:
			_anim.speed_scale = _speed / (RUN_CYCLE_SPEED * _model_scale)
		_:
			_anim.speed_scale = 1.0
