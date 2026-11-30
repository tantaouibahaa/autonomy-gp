extends Node3D

## Entry scene: the city from node_3d.tscn plus the autonomous ego car, its
## camera and HUD, and whatever Session says to run (free drive, a scenario,
## or the time-trial race).
##
## Keys: T autopilot on/off, 1-9 scenarios, N next scenario, 0 free drive, R race,
## G new random destination, L lidar view, V stack debug view, C camera,
## F2 graphics quality, F9 save the last 30 s as a replay, Esc quit.

const EGO_SCENE := preload("res://autonomy/ego/ego_car.tscn")
const CITY_SCENE := preload("res://node_3d.tscn")
const FREE_START := ["RoadManager/Cross_S1/RP_001/pR0_nR0", 10.0]
const RACE_START := ["RoadManager/HW_Onramp/HW_01/pF1_nF1", 4.0]

var city: Node3D
@onready var hud: Hud = $Hud
@onready var cam: ChaseCamera = $ChaseCamera

var network: TrafficNetwork
var ego: VehicleBody3D
var director: ScenarioDirector
var race: RaceMode
var debug_view: DebugView
var recorder: Recorder
var _seed := 0


func _enter_tree() -> void:
	_seed = Session.config.seed
	if _seed == 0:
		_seed = randi() % 100000 + 1
	seed(_seed)
	if Session.batch and Session.config.mode == "free":
		return # the batch parent process only relaunches itself
	city = CITY_SCENE.instantiate()
	city.name = "City"
	add_child(city)
	move_child(city, 0)
	CityLook.apply(city)
	var gfx := Graphics.saved()
	var args := OS.get_cmdline_user_args()
	if args.find("--gfx") >= 0 and args.find("--gfx") + 1 < args.size():
		gfx = args[args.find("--gfx") + 1]
	Graphics.apply(get_viewport(), city, gfx)


func _ready() -> void:
	if Session.batch and Session.config.mode == "free":
		set_physics_process(false)
		return # the batch parent process only relaunches itself
	var stray := city.get_node_or_null("RoadManager/PlayerCar")
	if stray:
		stray.free() # replaced by the ego car below
	network = city.get_node("TrafficNetwork")
	if DisplayServer.get_name() != "headless":
		# Signals build their meshes in _ready: batch once everything is in.
		_batch.call_deferred()

	var mode: String = Session.config.mode
	var start: Array = FREE_START
	if mode == "scenario":
		start = Scenarios.get_def(Session.config.scenario).start
	elif mode == "race":
		start = RACE_START
	ego = EGO_SCENE.instantiate()
	add_child(ego)
	_place(ego, city.get_node(start[0]), start[1])

	var params: Dictionary = {}
	if mode == "scenario":
		params = Scenarios.params_of(Scenarios.get_def(Session.config.scenario), Session.config.get("params", {}))
	DriverProfile.aggressive_share = params.get("aggressive_share", Scenarios.GLOBAL_PARAMS.aggressive_share)
	var seeder := city.get_node("TrafficSeeder")
	seeder.rng_seed = _seed
	seeder.car_count = int(params.get("car_count", seeder.car_count))
	seeder.keep_clear_of = seeder.get_path_to(ego)

	cam.target = ego
	hud.ego = ego
	debug_view = DebugView.new()
	debug_view.name = "DebugView"
	debug_view.ego = ego
	add_child(debug_view)
	hud.seed_value = _seed
	var args := OS.get_cmdline_user_args()
	Prof.enabled = "--prof" in args
	if "--bench" in args and not Session.batch:
		var bench := Bench.new()
		bench.name = "Bench"
		var i := args.find("--bench")
		if i + 1 < args.size() and args[i + 1].is_valid_float():
			bench.duration = float(args[i + 1])
		var c := args.find("--crash-shot")
		if c >= 0 and c + 1 < args.size():
			bench.crash_shot = args[c + 1]
		var j := args.find("--shot")
		if j >= 0 and j + 1 < args.size():
			bench.shot = args[j + 1]
		add_child(bench)
	if Session.demo_view >= 0:
		debug_view.visible = "--debug-view" in OS.get_cmdline_user_args()
		# The beams would bury the debug view: one or the other.
		ego.front_lidar.show_debug = not debug_view.visible
		ego.surround_lidar.show_debug = not debug_view.visible
		cam.view = Session.demo_view

	if not network.is_built:
		await network.built
	await get_tree().physics_frame # let the seeder place its cars first
	ego.autopilot.setup(network) # the lane graph is complete now
	if "--dump-merges" in OS.get_cmdline_user_args():
		_dump_merges()
		get_tree().quit()
		return
	# The stack's own noise sources get seeds derived from the run's, without
	# drawing from the global stream the world uses.
	ego.autopilot.ekf = PoseEKF.new(_seed * 7 + 1)
	ego.front_lidar.rng.seed = _seed * 7 + 2
	ego.surround_lidar.rng.seed = _seed * 7 + 3
	ego.get_node("LightCamera").rng.seed = _seed * 7 + 4
	ego.autopilot.longitudinal = Session.policy
	ego.autopilot.policy_path = Session.policy_file
	ego.autopilot.use_ekf = not "ekf" in Session.ablate
	ego.perception.ground_truth_association = "tracker" in Session.ablate
	ego.autopilot.use_frenet = not "frenet" in Session.ablate
	ego.autopilot.behaviour.occlusion_enabled = not "occlusion" in Session.ablate
	if "noise" in Session.ablate:
		for l in [ego.front_lidar, ego.surround_lidar]:
			l.range_noise = 0.0
			l.angle_noise_deg = 0.0
			l.dropout = 0.0
			l.ghost_rate = 0.0
	if "prediction" in Session.ablate:
		ego.autopilot.behaviour.prediction = null
	ego.autopilot.log_policy = Session.log_policy and mode == "scenario"

	match mode:
		"scenario":
			director = ScenarioDirector.new()
			director.name = "ScenarioDirector"
			add_child(director)
			director.finished.connect(_on_scenario_finished)
			director.start(Scenarios.get_def(Session.config.scenario), ego, city, network, _seed,
					Session.config.get("params", {}))
			if Session.record != "":
				recorder = Recorder.new()
				recorder.name = "Recorder"
				recorder.ego = ego
				recorder.city = city
				recorder.network = network
				add_child(recorder)
			hud.director = director
		"race":
			race = RaceMode.new()
			race.name = "RaceMode"
			add_child(race)
			race.start(ego, city, network, Session.config.laps)
			race.finished.connect(Session.report_race)
			hud.race = race
		_:
			ego.autopilot.arrived.connect(_random_goal)
			_random_goal()
	if not Session.batch and recorder == null:
		# Interactive: always keep the last 30 s, F9 saves them as a replay
		# (for the "it did something weird and I can't reproduce it" moments).
		recorder = Recorder.new()
		recorder.name = "Recorder"
		recorder.ego = ego
		recorder.city = city
		recorder.network = network
		recorder.keep_seconds = 30.0
		add_child(recorder)


func _batch() -> void:
	CrashFx.prewarm(self)
	var vehicles := city.get_node_or_null("RoadManager/vehicles")
	var n := Batcher.run(city, [vehicles] if vehicles else [])
	print_verbose("batched %d static meshes" % n)


func _place(car: VehicleBody3D, lane: RoadLane, offset: float) -> void:
	var sp: Array = network.sample(lane, offset)
	var dir: Vector3 = sp[1]
	dir.y = 0
	car.global_transform = Transform3D(Basis.looking_at(-dir.normalized(), Vector3.UP), sp[0] + Vector3.UP * 0.35)
	car.reset_physics_interpolation()


func _random_goal() -> void:
	var options := network.lanes.filter(func(l): return not l.has_meta("turn") \
			and network.lane_length(l) > 40.0 and network._junction_of(l) == null)
	for _i in 20:
		var lane: RoadLane = options.pick_random()
		var off := randf_range(10.0, network.lane_length(lane) - 25.0)
		if network.sample(lane, off)[0].distance_to(ego.global_position) > 150.0 \
				and ego.autopilot.set_goal(lane, off):
			hud.flash("New destination: %s" % _lane_label(lane))
			return


func _lane_label(lane: RoadLane) -> String:
	return str(city.get_path_to(lane)).replace("RoadManager/", "")


func _on_scenario_finished(result: Dictionary) -> void:
	hud.show_result(result)
	result.policy = ego.autopilot.longitudinal
	if ego.autopilot.log_policy and not ego.autopilot.policy_log.is_empty():
		var tag := "%s_%d_%d" % [result.scenario, result.seed, absi(hash(JSON.stringify(Session.config.get("params", {})))) % 100000]
		var p := Session.out_dir.path_join("policy_data/%s_%s.jsonl" % [Session.policy, tag])
		DirAccess.make_dir_recursive_absolute(p.get_base_dir())
		var f := FileAccess.open(p, FileAccess.WRITE)
		for row in ego.autopilot.policy_log:
			f.store_line(JSON.stringify(row))
		f.close()
	if recorder and (Session.record == "all" or not result.passed):
		var name := "%s_%d" % [result.scenario, result.seed]
		if Session.config.get("tag", "") != "":
			name += "_%s%d" % [Session.config.tag, absi(hash(JSON.stringify(Session.config.get("params", {})))) % 10000]
		var path := Session.out_dir.path_join("replays/%s.json" % name)
		recorder.save(path, {scenario = result.scenario, seed = result.seed, passed = result.passed,
				failures = result.failures, params = result.get("params", {})})
		result.replay = ProjectSettings.globalize_path(path)
	if Session.batch:
		Session.report(result)
	else:
		print(JSON.stringify(result))
		if Session.demo_view >= 0:
			# --demo (e.g. under --write-movie): hold the result a moment, then quit.
			get_tree().create_timer(2.0).timeout.connect(get_tree().quit)


func _unhandled_input(event: InputEvent) -> void:
	if not event is InputEventKey or not event.pressed or event.echo:
		return
	var key: int = event.keycode
	var names := Scenarios.names()
	if key >= KEY_1 and key <= KEY_9 and key - KEY_1 < names.size():
		Session.start("scenario", names[key - KEY_1], 0)
	match key:
		KEY_0:
			Session.start("free")
		KEY_N:
			# Next scenario (there are more than nine).
			var i := names.find(Session.config.scenario) if Session.config.mode == "scenario" else -1
			Session.start("scenario", names[(i + 1) % names.size()], 0)
		KEY_R:
			Session.start("race")
		KEY_T:
			ego.autonomous = not ego.autonomous
			hud.flash("Autopilot ON" if ego.autonomous else "Manual driving")
		KEY_G:
			_random_goal()
		KEY_L:
			ego.front_lidar.show_debug = not ego.front_lidar.show_debug
			ego.surround_lidar.show_debug = ego.front_lidar.show_debug
		KEY_V:
			debug_view.visible = not debug_view.visible
		KEY_C:
			cam.cycle()
		KEY_F9:
			if recorder:
				var stamp := Time.get_datetime_string_from_system().replace(":", "-")
				var path := "user://replays/%s_seed%d.json" % [stamp, _seed]
				DirAccess.make_dir_recursive_absolute(ProjectSettings.globalize_path("user://replays"))
				recorder.save(path, {scenario = Session.config.get("scenario", "free"), seed = _seed, passed = true,
						failures = [], params = {}})
				hud.flash("Saved the last 30 s: %s" % ProjectSettings.globalize_path(path))
				print("replay saved: ", ProjectSettings.globalize_path(path))
		KEY_F2:
			var p := Graphics.next(Graphics.current)
			Graphics.apply(get_viewport(), city, p)
			Graphics.save(p)
			hud.flash("Graphics: %s" % p)
		KEY_ESCAPE:
			get_tree().quit()


## --dump-merges: print every merge (debugging the merge geometry).
func _dump_merges() -> void:
	var seen := {}
	for lane in network._merge_of:
		var rec: Dictionary = network._merge_of[lane]
		if rec.into in seen:
			continue
		seen[rec.into] = true
		var s := "into %s (at %.1f):" % [city.get_path_to(rec.into), rec.at]
		for f in rec.feeders:
			s += "  %s%s end %.0f %.1f m/s" % [city.get_path_to(f.lane), " [through]" if f.lane == rec.through else "",
					f.end, network.speed_limit(f.lane)]
		print(s)
