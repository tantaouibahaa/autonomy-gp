extends Node

## Autoload that survives scene reloads: what the next run of sim.tscn should
## do (free drive, a scenario, the race) and, in batch mode, the queue of runs
## and their results.
##
## Batch mode, from the project folder:
##   godot --headless --path . -- --scenarios all [--seeds 1,2,3] [--jobs 6] [--out results]
##   godot --headless --path . -- --scenarios regressions
##   godot --headless --path . -- --fuzz 50 --template cut_in,all [--search cem] [--shrink]
##                                [--seed 1] [--jobs 6] [--promote]
##   godot --headless --path . -- --race [--laps 2]
##
## The process you start is only the coordinator: it splits the runs into
## job files and starts `--jobs` workers (default 1), each a copy of itself
## with `--fixed-fps 60 --jobfile <file>`, so the simulation runs as fast as
## the CPU allows while physics still steps at exactly 60 Hz. Workers run
## their jobs one after the other and write the results next to the job file;
## the coordinator merges them, writes the result files and exits with 1 if
## anything failed.

const SIM := "res://autonomy/sim.tscn"
## A worker that prints nothing for this long (wall clock) is killed.
const WORKER_SILENCE_LIMIT := 300.0

## {mode: "free"/"scenario"/"race", scenario, seed, laps, params}
var config := {mode = "free", scenario = "", seed = 0, laps = 3, params = {}}
var batch := false
## --trace: print the car's state once a second during scenario runs.
var trace := false
## --trace-from T: per-frame object dump from scenario time T on.
var trace_from := -1.0
var queue: Array = []
var results: Array = []
var out_dir := "res://results"
var race_result := {}
## Camera view for --demo runs, -1 otherwise.
var demo_view := -1
## "--record": save a replay of every run; "--record-failures": of failed runs.
var record := ""
## --policy rules|learned|shielded: who sets the ego car's acceleration.
var policy := "rules"
## --policy-file res://...json: the learned policy's weights.
var policy_file := "res://autonomy/learning/policy_dagger.json"
## --log-policy: write (observation, expert action) pairs for imitation learning.
var log_policy := false
## --ablate ekf,tracker,prediction,frenet,occlusion: switch parts of the stack
## back to their simple versions (true pose, oracle perception, constant
## velocity prediction, no lateral planning, no occlusion speed limit).
var ablate: PackedStringArray = []

var _jobfile := ""
var _run_time := 0.0
var _reported := true


## Batch watchdog: a run that never reports (script error, stuck scene) is
## recorded as a failure instead of hanging the batch.
func _physics_process(delta: float) -> void:
	if not batch or _reported or config.mode != "scenario":
		return
	_run_time += delta
	var limit: float = Scenarios.get_def(config.scenario).time_limit + 30.0
	if _run_time > limit:
		report({scenario = config.scenario, seed = config.seed, params = config.get("params", {}), passed = false,
				failures = ["watchdog: run never finished"], reached_goal = false, time = _run_time,
				collisions = -1, red_light_violations = -1, min_ped_distance = -1.0,
				lane_dev_mean = -1.0, lane_dev_max = -1.0, jerk_rms = -1.0, jerk_max = -1.0,
				max_decel = -1.0, distance = -1.0, min_ttc = -1.0, ttc_critical_time = -1.0,
				rss_violation_time = -1.0, rss_min_ratio = -1.0, hard_brakes = -1})


func _enter_tree() -> void:
	# The main scene enters the tree before autoloads get _ready, and sim.gd
	# needs to know right away whether this is a batch run.
	var args := OS.get_cmdline_user_args()
	batch = "--race" in args or "--scenarios" in args or "--fuzz" in args or "--jobfile" in args
	# --demo <scenario>: play one scenario with the lidar view on (for captures).
	# --seed N: a fixed seed for interactive runs too (free drive, --bench).
	if not batch and _arg(args, "--seed") != "":
		config.seed = int(_arg(args, "--seed"))
	var demo := _arg(args, "--demo")
	if demo != "" and not batch:
		config = {mode = "scenario", scenario = demo, seed = int(_arg(args, "--seeds", "1")), laps = 0, params = {}}
		demo_view = int(_arg(args, "--view", "1"))


func _ready() -> void:
	var args := OS.get_cmdline_user_args()
	if not batch:
		return
	trace = "--trace" in args
	trace_from = float(_arg(args, "--trace-from", "-1"))
	record = "all" if "--record" in args else ("failures" if "--record-failures" in args else "")
	policy = _arg(args, "--policy", "rules")
	policy_file = _arg(args, "--policy-file", policy_file)
	log_policy = "--log-policy" in args
	if _arg(args, "--ablate") != "":
		ablate = _arg(args, "--ablate").split(",")
	out_dir = _arg(args, "--out", "res://results")
	_jobfile = _arg(args, "--jobfile")
	if _jobfile != "":
		_start_worker()
	else:
		_coordinate.call_deferred(args)


## Start a run interactively (from the in-game keys).
func start(mode: String, scenario := "", run_seed := 0) -> void:
	config = {mode = mode, scenario = scenario, seed = run_seed if run_seed != 0 else randi() % 100000 + 1,
			laps = 3, params = {}}
	get_tree().change_scene_to_file(SIM)


# --- worker ---------------------------------------------------------------------

func _start_worker() -> void:
	var f := FileAccess.open(_jobfile, FileAccess.READ)
	queue = JSON.parse_string(f.get_as_text())
	f.close()
	for j in queue:
		j.seed = int(j.seed)
		j.laps = int(j.get("laps", 0))
	_next.call_deferred()


## Called by sim.gd when a scenario run ends.
func report(result: Dictionary) -> void:
	if not batch or _reported:
		return
	_reported = true
	result.tag = config.get("tag", "")
	result.case = config.get("case", -1)
	if config.has("id"):
		result.id = config.id
	results.append(result)
	print(_line(result))
	_next.call_deferred()


func report_race(result: Dictionary) -> void:
	race_result = result
	print("race: ", JSON.stringify(result))
	if batch:
		_reported = true
		result.mode = "race"
		results.append(result)
		_next.call_deferred()


func _next() -> void:
	if queue.is_empty():
		var f := FileAccess.open(_jobfile + ".out.json", FileAccess.WRITE)
		f.store_string(JSON.stringify(results))
		f.close()
		get_tree().quit(0)
		return
	config = queue.pop_front()
	_run_time = 0.0
	_reported = false
	get_tree().change_scene_to_file(SIM)


static func _line(r: Dictionary) -> String:
	if r.get("mode", "") == "race":
		return "race: best lap %.2f s" % r.get("best_lap", -1.0)
	var line := "%-14s seed %-5d %s  t=%6.1fs  coll=%d  red=%d  ped=%5.2fm  dev=%.2f/%.2fm  jerk=%.1f  lat=%.1f  stops=%d/%d/%d  ttc=%.1fs  rss=%.1fs" % [
			r.scenario, r.seed, "PASS" if r.passed else "FAIL", r.time,
			r.collisions, r.red_light_violations, r.min_ped_distance,
			r.lane_dev_mean, r.lane_dev_max, r.jerk_rms, r.get("lat_accel_max", -1.0),
			r.get("stops", -1), r.get("unforced_stops", -1), r.get("lane_change_stops", -1), r.min_ttc, r.rss_violation_time]
	if r.get("id", "") != "":
		line = "[%s] " % r.id + line
	if not r.passed:
		line += "  <- " + ", ".join(r.failures)
	return line


# --- coordinator ------------------------------------------------------------------

func _coordinate(args: PackedStringArray) -> void:
	out_dir = _arg(args, "--out", "res://results")
	if out_dir.is_relative_path() and not out_dir.contains("://"):
		out_dir = ProjectSettings.globalize_path("res://").path_join(out_dir) # relative to the project
	elif out_dir.begins_with("res://") or out_dir.begins_with("user://"):
		out_dir = ProjectSettings.globalize_path(out_dir)
	var jobs_n := maxi(int(_arg(args, "--jobs", "1")), 1)
	var seeds := PackedInt32Array()
	for x in _arg(args, "--seeds", "1,2,3").split(","):
		seeds.append(int(x))
	var code := 0
	if "--race" in args:
		var laps := int(_arg(args, "--laps", "1"))
		var res := _run_jobs([{mode = "race", scenario = "", seed = seeds[0], laps = laps, params = {}}], 1)
		if not res.is_empty():
			race_result = res[0]
			race_result.erase("mode")
			_write_json("race_result.json", race_result)
		code = 0 if not res.is_empty() else 1
	elif "--fuzz" in args:
		code = _fuzz(args, jobs_n)
	else:
		var scen := _arg(args, "--scenarios", "all")
		var jobs := []
		if scen.begins_with("cases:"):
			# A JSON list of {scenario, seed, params} (e.g. fuzz findings) to re-run.
			for r in JSON.parse_string(FileAccess.get_file_as_string(scen.substr(6))):
				jobs.append({mode = "scenario", scenario = r.scenario, seed = int(r.seed), params = r.params,
						laps = 0, id = r.get("id", "%s-%d" % [r.scenario, int(r.seed)])})
		elif scen == "regressions":
			for r in Scenarios.regressions():
				jobs.append({mode = "scenario", scenario = r.scenario, seed = int(r.seed), params = r.params,
						laps = 0, id = r.id})
		else:
			# --params '{"green_left": 5.6}': knobs for every run (to replay a fuzz case).
			var fixed: Dictionary = {}
			if _arg(args, "--params") != "":
				fixed = JSON.parse_string(_arg(args, "--params"))
			var names := Scenarios.names() if scen == "all" else scen.split(",")
			for n in names:
				if Scenarios.get_def(n).is_empty():
					printerr("Unknown scenario: ", n, " (have: ", ", ".join(Scenarios.names()), ")")
					get_tree().quit(2)
					return
				for s in seeds:
					jobs.append({mode = "scenario", scenario = n, seed = s, laps = 0, params = fixed})
		print("autonomy-gp batch: %d run(s) on %d worker(s)" % [jobs.size(), jobs_n])
		results = _run_jobs(jobs, jobs_n)
		if scen == "regressions":
			code = _write_regressions()
		elif scen.begins_with("cases:"):
			_write_json("cases_results.json", {runs = results})
			var failed := results.filter(func(r): return not r.passed).size()
			print("%d/%d passed" % [results.size() - failed, results.size()])
			code = 0 if failed == 0 else 1
		else:
			_write_results()
			var failed := results.filter(func(r): return not r.passed).size() + jobs.size() - results.size()
			print("%d/%d passed" % [jobs.size() - failed, jobs.size()])
			code = 0 if failed == 0 else 1
	get_tree().quit(code)


func _fuzz(args: PackedStringArray, jobs_n: int) -> int:
	var t := _arg(args, "--template", "all")
	var names := Scenarios.names() if t == "all" else PackedStringArray(t.split(","))
	var fz := Fuzzer.new(names, int(_arg(args, "--fuzz", "20")), int(_arg(args, "--seed", "1")),
			_arg(args, "--search", "uniform"))
	fz.generations = int(_arg(args, "--generations", "4"))
	fz.do_shrink = "--shrink" in args
	fz.shrink_max = int(_arg(args, "--shrink-max", "3"))
	var jobs := fz.first_jobs()
	print("autonomy-gp fuzz: %s, %d run(s) per template (%s) on %d worker(s)" % [
			",".join(names), fz.budget, fz.search, jobs_n])
	while not jobs.is_empty():
		var res := _run_jobs(jobs, jobs_n)
		jobs = fz.next_jobs(res)
		if not jobs.is_empty():
			print("-- next batch: %d run(s) (%s)" % [jobs.size(), jobs[0].tag])
	var label := _arg(args, "--label", "fuzz")
	var doc := {
		generated_by = "godot --headless --path . -- " + " ".join(args),
		engine = Engine.get_version_info().string,
		search = fz.search,
		summary = fz.summary(),
		regression_candidates = fz.candidates,
		runs = fz.results,
	}
	_write_json("fuzz/%s.json" % label, doc)
	print("\n%-14s %5s %6s %8s  %s" % ["template", "runs", "failed", "per 1000", "failures"])
	var any_failed := false
	for k in doc.summary:
		var s: Dictionary = doc.summary[k]
		any_failed = any_failed or s.failed > 0
		print("%-14s %5d %6d %8d  %s" % [k, s.runs, s.failed, s.failures_per_1000, JSON.stringify(s.by_failure)])
	if not fz.candidates.is_empty():
		print("\nregression candidates:")
		for c in fz.candidates:
			print("  %s seed %d %s  <- %s" % [c.scenario, c.seed, JSON.stringify(c.params), ", ".join(c.failures)])
		if "--promote" in args:
			Scenarios.add_regressions(fz.candidates, label)
			print("added to ", Scenarios.REGRESSIONS_PATH)
	# Fuzzing is exploration: failures are findings, not a broken build.
	return 1 if "--fail-on-findings" in args and any_failed else 0


## Run `jobs` on `n` worker processes; returns their results.
func _run_jobs(jobs: Array, n: int) -> Array:
	var dir := ProjectSettings.globalize_path("user://jobs")
	DirAccess.make_dir_recursive_absolute(dir)
	n = mini(n, jobs.size())
	var shards := []
	for i in n:
		shards.append([])
	# Deal the jobs out round robin, longest scenarios spread evenly.
	for i in jobs.size():
		shards[i % n].append(jobs[i])
	var workers := []
	var stamp := "%d_%d" % [OS.get_process_id(), Time.get_ticks_msec()]
	for i in n:
		var path := dir.path_join("jobs_%s_%d.json" % [stamp, i])
		var f := FileAccess.open(path, FileAccess.WRITE)
		f.store_string(JSON.stringify(shards[i]))
		f.close()
		var cmd := PackedStringArray(["--headless", "--path", ProjectSettings.globalize_path("res://"),
				"--fixed-fps", "60", "--", "--jobfile", path])
		if trace:
			cmd.append("--trace")
		if record != "":
			cmd.append("--record" if record == "all" else "--record-failures")
		if policy != "rules":
			cmd.append_array(["--policy", policy, "--policy-file", policy_file])
		if log_policy:
			cmd.append("--log-policy")
		if not ablate.is_empty():
			cmd.append_array(["--ablate", ",".join(ablate)])
		cmd.append_array(["--out", out_dir])
		if trace_from >= 0.0:
			cmd.append_array(["--trace-from", str(trace_from)])
		var proc := OS.execute_with_pipe(OS.get_executable_path(), cmd, false)
		if proc.is_empty():
			printerr("could not start a worker")
			continue
		workers.append({pid = proc.pid, io = proc.stdio, path = path, quiet = 0.0, done = false})
	var running := workers.size()
	while running > 0:
		var any := false
		for w in workers:
			if w.done:
				continue
			var line: String = w.io.get_line()
			while line != "":
				any = true
				w.quiet = 0.0
				if not line.begins_with("Godot Engine"):
					print(line)
				line = w.io.get_line()
			if not OS.is_process_running(w.pid):
				w.done = true
				running -= 1
			elif w.quiet > WORKER_SILENCE_LIMIT:
				printerr("worker %d silent for %.0f s, killing it" % [w.pid, w.quiet])
				OS.kill(w.pid)
				w.done = true
				running -= 1
		if not any:
			OS.delay_msec(25)
			for w in workers:
				w.quiet += 0.025
	var out := []
	for w in workers:
		var path: String = w.path + ".out.json"
		if FileAccess.file_exists(path):
			var parsed: Variant = JSON.parse_string(FileAccess.get_file_as_string(path))
			if parsed is Array:
				for r in parsed:
					# JSON numbers come back as floats.
					for k in ["seed", "case", "collisions", "red_light_violations", "hard_brakes", "route_replans",
							"stops", "unforced_stops", "lane_change_stops", "lane_changes", "npc_crashes"]:
						if r.has(k):
							r[k] = int(r[k])
				out.append_array(parsed)
			DirAccess.remove_absolute(path)
		else:
			printerr("worker %s left no results (crashed?)" % w.path.get_file())
		DirAccess.remove_absolute(w.path)
	return out


func _write_json(rel: String, doc: Variant) -> void:
	var path := out_dir.path_join(rel)
	DirAccess.make_dir_recursive_absolute(path.get_base_dir())
	var f := FileAccess.open(path, FileAccess.WRITE)
	f.store_string(JSON.stringify(doc, "  ", false))
	f.close()
	print("wrote ", ProjectSettings.globalize_path(path))


func _write_results() -> void:
	# Order like the job list: by scenario, then seed.
	var order := Scenarios.names()
	results.sort_custom(func(a, b):
		var ia := order.find(a.scenario)
		var ib := order.find(b.scenario)
		return ia < ib or (ia == ib and a.seed < b.seed))
	var summary := {}
	for r in results:
		var s: Dictionary = summary.get_or_add(r.scenario, {runs = 0, passed = 0, collisions = 0,
				red_light_violations = 0, min_ped_distance = INF, lane_dev_max = 0.0, time = 0.0, jerk_rms = 0.0,
				min_ttc = INF, rss_violation_time = 0.0, hard_brakes = 0, lat_accel_max = 0.0, lat_jerk_rms = 0.0,
				stops = 0, unforced_stops = 0, lane_change_stops = 0, time_stopped = 0.0, off_road_time = 0.0,
				lane_change_min_speed = INF, npc_crashes = 0})
		s.runs += 1
		s.passed += 1 if r.passed else 0
		s.collisions += maxi(r.collisions, 0)
		s.red_light_violations += maxi(r.red_light_violations, 0)
		if r.min_ped_distance >= 0.0:
			s.min_ped_distance = minf(s.min_ped_distance, r.min_ped_distance)
		s.lane_dev_max = maxf(s.lane_dev_max, r.lane_dev_max)
		s.time += r.time
		s.jerk_rms += r.jerk_rms
		if r.min_ttc >= 0.0:
			s.min_ttc = minf(s.min_ttc, r.min_ttc)
		s.rss_violation_time += maxf(r.rss_violation_time, 0.0)
		s.hard_brakes += maxi(r.hard_brakes, 0)
		s.lat_accel_max = maxf(s.lat_accel_max, r.get("lat_accel_max", 0.0))
		s.lat_jerk_rms += r.get("lat_jerk_rms", 0.0)
		s.stops += int(r.get("stops", 0))
		s.unforced_stops += int(r.get("unforced_stops", 0))
		s.lane_change_stops += int(r.get("lane_change_stops", 0))
		s.time_stopped += r.get("time_stopped", 0.0)
		s.off_road_time += maxf(r.get("off_road_time", 0.0), 0.0)
		s.npc_crashes += int(r.get("npc_crashes", 0))
		if r.get("lane_change_min_speed", -1.0) >= 0.0:
			s.lane_change_min_speed = minf(s.lane_change_min_speed, r.lane_change_min_speed)
	for k in summary:
		var s: Dictionary = summary[k]
		s.time = snappedf(s.time / s.runs, 0.1)
		s.jerk_rms = snappedf(s.jerk_rms / s.runs, 0.01)
		s.rss_violation_time = snappedf(s.rss_violation_time / s.runs, 0.01)
		s.lat_jerk_rms = snappedf(s.lat_jerk_rms / s.runs, 0.01)
		s.time_stopped = snappedf(s.time_stopped / s.runs, 0.1)
		if s.lane_change_min_speed == INF:
			s.lane_change_min_speed = -1.0
		if s.min_ped_distance == INF:
			s.min_ped_distance = -1.0
		if s.min_ttc == INF:
			s.min_ttc = -1.0
	var doc := {
		generated_by = "godot --headless --path . -- " + " ".join(OS.get_cmdline_user_args()),
		engine = Engine.get_version_info().string,
		physics_hz = Engine.physics_ticks_per_second,
		criteria = {reach_goal = true, collisions = 0, red_light_violations = 0,
				min_ped_distance_m = Scenarios.MIN_PED_DISTANCE, max_lane_deviation_m = Scenarios.MAX_LANE_DEVIATION},
		summary = summary,
		runs = results,
	}
	_write_json("scenario_results.json", doc)
	var cols := ["scenario", "seed", "passed", "time", "reached_goal", "collisions", "red_light_violations",
			"min_ped_distance", "lane_dev_mean", "lane_dev_max", "jerk_rms", "jerk_max", "max_decel", "distance",
			"min_ttc", "ttc_critical_time", "rss_violation_time", "rss_min_ratio", "hard_brakes",
			"lat_accel_max", "lat_jerk_rms", "steer_rate_max", "stops", "unforced_stops", "lane_change_stops",
			"lane_change_min_speed", "time_stopped", "off_road_time", "npc_crashes"]
	var path := out_dir.path_join("scenario_results.csv")
	var csv := FileAccess.open(path, FileAccess.WRITE)
	csv.store_line(",".join(cols))
	for r in results:
		csv.store_line(",".join(cols.map(func(c): return str(r.get(c, "")))))
	csv.close()


## Regression cases: report each against what it is expected to do. Exit 1
## only if a case marked "pass" fails (open cases are known failures).
func _write_regressions() -> int:
	var cases := Scenarios.regressions()
	var rows := []
	var broken := 0
	for c in cases:
		var r: Dictionary = {}
		for x in results:
			if x.get("id", "") == c.id:
				r = x
		var ok: bool = not r.is_empty() and r.passed
		if c.get("expect", "fail") == "pass" and not ok:
			broken += 1
		rows.append({id = c.id, expect = c.get("expect", "fail"), passed = ok,
				failures = r.get("failures", ["no result"]), severity = Fuzzer.severity(r) if not r.is_empty() else -1.0})
	_write_json("regression_results.json", {cases = rows, runs = results})
	var fixed := rows.filter(func(x): return x.passed).size()
	print("regressions: %d/%d pass, %d expected to pass but failed" % [fixed, rows.size(), broken])
	return 1 if broken > 0 else 0


func _arg(args: PackedStringArray, key: String, default := "") -> String:
	var i := args.find(key)
	if i < 0:
		return default
	if i + 1 < args.size() and not args[i + 1].begins_with("--"):
		return args[i + 1]
	return "all" if key == "--scenarios" else default
