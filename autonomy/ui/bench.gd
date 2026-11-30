class_name Bench
extends Node

## --bench <seconds> [--shot file.png]: run the scene in a window, measure
## frame rate and per-tick CPU cost after a warm-up, print one line, quit.
##   godot --path . -- --bench 30 --seed 7 --shot results/bench.png

const WARMUP := 5.0

var duration := 30.0
## --crash-shot file.png: follow the first crash, save a frame, quit.
var crash_shot := ""
var shot := ""

var _t := 0.0
var _frames: PackedFloat32Array = []
var _physics_ms: PackedFloat32Array = []
var _process_ms: PackedFloat32Array = []
var _draws := 0.0
var _prims := 0.0
var _n := 0
var _gpu := 0.0
var _rcpu := 0.0


var _crashes := 0
var _crash_log: Array = []


func _ready() -> void:
	RenderingServer.viewport_set_measure_render_time(get_viewport().get_viewport_rid(), true)
	var net := get_tree().get_first_node_in_group("traffic_network")
	if net:
		net.crash.connect(func(a, b, s):
			_crashes += 1
			if crash_shot != "" and _crashes == 1:
				var cam := get_viewport().get_camera_3d()
				if cam is ChaseCamera:
					cam.target = a.body
					cam.view = 1
				get_tree().create_timer(1.2).timeout.connect(func():
					var img := get_viewport().get_texture().get_image()
					img.save_png(ProjectSettings.globalize_path("res://").path_join(crash_shot))
					print("bench: crash shot saved")
					get_tree().quit())
			_crash_log.append("t=%.1f %s at %s, %.1f m/s, %s/%s" % [_tick_t, "ego" if b.is_in_group("ego") else "npc",
					a.global_position.snapped(Vector3.ONE), s, a.blocked_by, a.lane.name if a.lane else "-"]))


var _ticks := 0
var _tick_t := 0.0


func _physics_process(delta: float) -> void:
	_tick_t += delta
	if _tick_t < WARMUP:
		Prof.reset()
		return
	_ticks += 1


func _process(delta: float) -> void:
	_t += delta
	if _t < WARMUP:
		return
	_frames.append(delta)
	_physics_ms.append(Performance.get_monitor(Performance.TIME_PHYSICS_PROCESS) * 1000.0)
	_process_ms.append(Performance.get_monitor(Performance.TIME_PROCESS) * 1000.0)
	_draws += Performance.get_monitor(Performance.RENDER_TOTAL_DRAW_CALLS_IN_FRAME)
	_prims += Performance.get_monitor(Performance.RENDER_TOTAL_PRIMITIVES_IN_FRAME)
	_n += 1
	_gpu += RenderingServer.viewport_get_measured_render_time_gpu(get_viewport().get_viewport_rid())
	_rcpu += RenderingServer.viewport_get_measured_render_time_cpu(get_viewport().get_viewport_rid())
	if _t >= WARMUP + duration:
		_finish()


func _finish() -> void:
	set_process(false)
	var sorted := _frames.duplicate()
	sorted.sort()
	var total := 0.0
	for f in _frames:
		total += f
	# 1% low: the frame rate of the slowest 1% of frames.
	var worst := sorted.slice(int(sorted.size() * 0.99))
	var worst_t := 0.0
	for f in worst:
		worst_t += f
	var ph := _physics_ms.duplicate()
	ph.sort()
	var ph_mean := 0.0
	for x in ph:
		ph_mean += x
	ph_mean /= maxf(ph.size(), 1)
	var size := get_viewport().get_visible_rect().size
	var line := "bench: %.1f fps avg, %.1f fps 1%% low, physics %.2f ms mean / %.2f ms p99, process %.2f ms, render cpu %.2f ms / gpu %.2f ms, %d draw calls, %.0fk prims, %dx%d, scale %.2f" % [
			_n / total, worst.size() / maxf(worst_t, 0.0001), ph_mean, ph[int(ph.size() * 0.99)] if not ph.is_empty() else 0.0,
			_mean(_process_ms), _rcpu / _n, _gpu / _n, _draws / _n, _prims / _n / 1000.0,
			int(size.x), int(size.y), get_viewport().scaling_3d_scale]
	print(line)
	print("bench: %d crashes (%.1f per 10 min)" % [_crashes, _crashes * 600.0 / maxf(_tick_t, 1.0)])
	for c in _crash_log.slice(0, 12):
		print("   ", c)
	if Prof.enabled:
		print("bench: CPU per physics tick\n", Prof.report(_ticks))
	if shot != "":
		var img := get_viewport().get_texture().get_image()
		var path := shot if shot.is_absolute_path() else ProjectSettings.globalize_path("res://").path_join(shot)
		DirAccess.make_dir_recursive_absolute(path.get_base_dir())
		img.save_png(path)
		print("bench: screenshot ", path)
	get_tree().quit()


static func _mean(a: PackedFloat32Array) -> float:
	var s := 0.0
	for x in a:
		s += x
	return s / maxf(a.size(), 1)
