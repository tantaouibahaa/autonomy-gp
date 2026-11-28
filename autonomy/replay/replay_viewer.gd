extends Control

## Top-down replay of a recorded run (Recorder):
##   godot --path . res://autonomy/replay/replay_viewer.tscn -- --replay results/replays/<file>.json
## Space play/pause, Left/Right step 1 s (Shift: 0.1 s), +/- zoom, F follow car,
## Esc quit. Ego: true pose filled, estimated pose outlined. NPC cars grey,
## pedestrians yellow, the stack's tracks as coloured circles with velocity
## arrows, its reference path green.

var data := {}
var frames: Array = []
var idx := 0
var playing := true
var zoom := 9.0
var follow := true
var center := Vector2.ZERO
var _acc := 0.0
var _font: Font


func _ready() -> void:
	_font = ThemeDB.fallback_font
	var args := OS.get_cmdline_user_args()
	var i := args.find("--replay")
	var path := args[i + 1] if i >= 0 and i + 1 < args.size() else ""
	if path == "" or not FileAccess.file_exists(path):
		push_error("usage: -- --replay <file.json>")
		return
	data = JSON.parse_string(FileAccess.get_file_as_string(path))
	frames = data.frames
	set_anchors_preset(Control.PRESET_FULL_RECT)


func _process(delta: float) -> void:
	position = Vector2.ZERO
	size = get_viewport_rect().size
	if frames.is_empty():
		return
	if playing:
		_acc += delta
		while _acc >= 0.1:
			_acc -= 0.1
			idx = mini(idx + 1, frames.size() - 1)
	queue_redraw()


func _unhandled_input(event: InputEvent) -> void:
	if not event is InputEventKey or not event.pressed:
		return
	var step := 1 if event.shift_pressed else 10
	match event.keycode:
		KEY_SPACE:
			playing = not playing
		KEY_RIGHT:
			idx = mini(idx + step, frames.size() - 1)
		KEY_LEFT:
			idx = maxi(idx - step, 0)
		KEY_EQUAL, KEY_PLUS, KEY_KP_ADD:
			zoom *= 1.25
		KEY_MINUS, KEY_KP_SUBTRACT:
			zoom /= 1.25
		KEY_F:
			follow = not follow
		KEY_ESCAPE:
			get_tree().quit()


func _w(x: float, z: float) -> Vector2:
	return (Vector2(x, z) - center) * zoom + size / 2.0


func _draw() -> void:
	draw_rect(Rect2(Vector2.ZERO, size), Color(0.08, 0.09, 0.1))
	if frames.is_empty():
		return
	var fr: Dictionary = frames[idx]
	if follow:
		center = Vector2(fr.ego[0], fr.ego[1])
	for lane in data.lanes:
		for k in range(1, lane.size()):
			draw_line(_w(lane[k - 1][0], lane[k - 1][1]), _w(lane[k][0], lane[k][1]), Color(0.3, 0.32, 0.35), 1.0)
	for k in range(1, fr.path.size()):
		draw_line(_w(fr.path[k - 1][0], fr.path[k - 1][1]), _w(fr.path[k][0], fr.path[k][1]), Color(0.3, 1, 0.5), 2.0)
	for n in fr.npcs:
		_car(Vector2(n[0], n[1]), n[2], Color(0.6, 0.6, 0.6), true)
	for p in fr.peds:
		draw_circle(_w(p[0], p[1]), 0.4 * zoom, Color(1, 0.85, 0.2))
	for t in fr.tracks:
		var col := Color(0.3, 0.6, 1) if t[1] == "vehicle" else (Color(1, 0.8, 0.2) if t[1] == "pedestrian" else Color(1, 0.45, 0.1))
		if t[6]:
			col = Color(1, 0.1, 0.1)
		var c := _w(t[2], t[3])
		draw_arc(c, 1.2 * zoom, 0, TAU, 20, col, 2.0)
		draw_line(c, _w(t[2] + t[4], t[3] + t[5]), col, 2.0)
	_car(Vector2(fr.ego[0], fr.ego[1]), fr.ego[2], Color(0.2, 0.9, 1.0), true)
	draw_arc(_w(fr.est[0], fr.est[1]), 1.0 * zoom, 0, TAU, 20, Color(1, 1, 1), 1.5)
	var info: Dictionary = data.info
	var lines := ["%s  seed %d  %s" % [info.get("scenario", "?"), int(info.get("seed", 0)), "PASS" if info.get("passed", false) else "FAIL " + str(info.get("failures", []))],
			"t = %.1f s   v = %.1f m/s   target %.1f   %s (%s)" % [fr.t, fr.ego[3], fr.target, fr.state, fr.reason],
			"frame %d / %d   %s   space play, arrows step, +/- zoom, F follow" % [idx + 1, frames.size(), "playing" if playing else "paused"]]
	draw_rect(Rect2(0, 0, size.x, 22 * lines.size() + 24), Color(0, 0, 0, 0.6))
	for k in lines.size():
		draw_string(_font, Vector2(16, 36 + 22 * k), lines[k], HORIZONTAL_ALIGNMENT_LEFT, -1, 18)


func _car(p: Vector2, heading: float, col: Color, filled: bool) -> void:
	var e1 := Vector2(cos(heading), sin(heading)) * 2.2
	var e2 := Vector2(-sin(heading), cos(heading)) * 0.95
	var pts := PackedVector2Array([_w(p.x + e1.x + e2.x, p.y + e1.y + e2.y), _w(p.x + e1.x - e2.x, p.y + e1.y - e2.y),
			_w(p.x - e1.x - e2.x, p.y - e1.y - e2.y), _w(p.x - e1.x + e2.x, p.y - e1.y + e2.y)])
	if filled:
		draw_colored_polygon(pts, col)
	else:
		pts.append(pts[0])
		draw_polyline(pts, col, 2.0)
