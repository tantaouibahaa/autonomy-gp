class_name Perception
extends Node

## Turns raw sensor returns into tracked objects:
##
##   lidar returns + forward ShapeCast  (in the car's *estimated* world frame)
##     -> Clustering   Euclidean clusters per segmentation label, L-shape
##                     boxes for vehicles
##     -> Tracker      gating + Hungarian assignment, linear KF (CV) / UKF (CTRV),
##                     tentative -> confirmed -> deleted track management
##
## Segmentation is still ground-truth assisted: each return carries the class
## of the collision layer it hit, the way a segmentation network would label
## it (ghost returns are "unknown"). Everything else is estimated.
##
## `ground_truth_association` switches back to the old shortcut, returns
## grouped by the body they hit, for A/B comparisons ("oracle" perception).

## Lidars and the ShapeCast to read, as NodePaths relative to this node.
@export var lidar_paths: Array[NodePath] = []
@export var shapecast_path: NodePath
## Seconds an object survives without returns before it is dropped.
@export var forget_after := 0.8
@export var velocity_smoothing := 0.25
@export var ground_truth_association := false

## id -> {id, cls, pos, vel, points: Array[Vector3], last_seen, age, cov, heading, ...}
var objects := {}
## Every return of the last frame: Array of {point, cls}.
var points: Array = []
## Clusters of the last frame (Clustering.detect()), for the debug view.
var detections: Array = []
## Closest return of the forward ShapeCast, or {} if clear.
var shapecast_hit := {}
## Bodies the sensors hit last frame, for the metrics only: instance id -> body.
var visible_truth := {}
## True world -> estimated world (the localization error), set by the autopilot.
var pose_correction := Transform3D.IDENTITY
var tracker := Tracker.new()
var clustering := Clustering.new()

var _lidars: Array[Lidar] = []
var _shapecast: ShapeCast3D
var _time := 0.0
var _births := 0


func _ready() -> void:
	for p in lidar_paths:
		var l := get_node_or_null(p) as Lidar
		if l:
			_lidars.append(l)
	_shapecast = get_node_or_null(shapecast_path) as ShapeCast3D
	tracker.forget_after = forget_after


func lidars() -> Array[Lidar]:
	return _lidars


## Scan every sensor and update the tracks. Called by the autopilot each frame.
func update(delta: float) -> void:
	_time += delta
	points.clear()
	visible_truth.clear()
	var by_body := {} # id -> Array[Vector3], for the ground-truth association mode
	var cls_of := {}
	var t0 := Prof.begin()
	for lidar in _lidars:
		lidar.scan()
		for h in lidar.hits:
			_add(by_body, cls_of, h.get("collider"), pose_correction * h.point, h.cls)
	shapecast_hit = {}
	if _shapecast:
		_shapecast.force_shapecast_update()
		var best := INF
		for i in _shapecast.get_collision_count():
			var c := _shapecast.get_collider(i)
			if c == null:
				continue
			var p := pose_correction * _shapecast.get_collision_point(i)
			_add(by_body, cls_of, c, p, Lidar.classify(c))
			var d := p.distance_to(pose_correction * _shapecast.global_position)
			if d < best:
				best = d
				shapecast_hit = {point = p, distance = d, cls = Lidar.classify(c)}
	Prof.end("ego.lidar", t0)
	if ground_truth_association:
		_oracle(by_body, cls_of, delta)
		return
	var sensor: Vector3 = pose_correction * (_lidars[-1].global_position if not _lidars.is_empty() else get_parent().global_position)
	t0 = Prof.begin()
	detections = clustering.detect(points, sensor)
	Prof.end("ego.clustering", t0)
	t0 = Prof.begin()
	var before: int = tracker._next_id
	tracker.step(detections, delta, _time, clustering, sensor)
	objects = tracker.objects(sensor.y - 0.5)
	Prof.end("ego.tracker", t0)
	_births += tracker._next_id - before


func _add(by_body: Dictionary, cls_of: Dictionary, collider: Object, p: Vector3, cls: String) -> void:
	points.append({point = p, cls = cls})
	if collider == null:
		return # a ghost return: no body behind it
	var id := collider.get_instance_id()
	visible_truth[id] = collider
	by_body.get_or_add(id, []).append(p)
	cls_of[id] = cls


## The old shortcut: one object per body hit, velocity from its centroid.
func _oracle(frame: Dictionary, cls_of: Dictionary, delta: float) -> void:
	for id in frame:
		var pts: Array = frame[id]
		var c := Vector3.ZERO
		for p in pts:
			c += p
		c /= pts.size()
		var o: Dictionary = objects.get(id, {})
		if o.is_empty():
			o = {id = id, cls = cls_of[id], pos = c, vel = Vector3.ZERO, age = 0.0}
			objects[id] = o
		else:
			var dt: float = maxf(_time - o.last_seen, delta)
			var v: Vector3 = (c - o.pos) / dt
			v.y = 0.0
			# Centroids of partial views jump around; ignore implausible jumps.
			if v.length() < 45.0:
				o.vel = o.vel.lerp(v, velocity_smoothing)
			o.pos = c
			o.age += dt
		o.points = pts
		o.last_seen = _time
	for id in objects.keys():
		var o: Dictionary = objects[id]
		if _time - o.last_seen > forget_after:
			objects.erase(id)
		elif not id in frame:
			o.pos += o.vel * delta
			var shifted := []
			for p in o.points:
				shifted.append(p + o.vel * delta)
			o.points = shifted
