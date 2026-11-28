extends TestCase


func test_sampled_params_stay_in_range() -> void:
	var rng := RandomNumberGenerator.new()
	rng.seed = 4
	for def in Scenarios.ALL:
		var ranges := Scenarios.GLOBAL_FUZZ.duplicate()
		ranges.merge(def.get("fuzz", {}), true)
		for i in 20:
			var p := Scenarios.sample_params(def, rng)
			for k in ranges:
				var r: Array = ranges[k]
				if Fuzzer._numeric(r):
					check(p[k] >= r[0] - 1e-6 and p[k] <= r[1] + 1e-6, "%s.%s = %s outside %s" % [def.name, k, p[k], r])
				else:
					check(p[k] in r, "%s.%s = %s not a choice" % [def.name, k, p[k]])


func test_severity_orders_failures_above_near_misses() -> void:
	var crash := {collisions = 1, reached_goal = true, min_ttc = 0.5}
	var near := {collisions = 0, reached_goal = true, min_ttc = 0.8, min_ped_distance = 1.5}
	var calm := {collisions = 0, reached_goal = true, min_ttc = -1.0, min_ped_distance = 8.0}
	check(Fuzzer.severity(crash) > Fuzzer.severity(near), "a crash is worse than a near miss")
	check(Fuzzer.severity(near) > Fuzzer.severity(calm), "a near miss is worse than a calm run")


func test_cem_concentrates_on_the_bad_region() -> void:
	# Fake runs where severity grows with the trigger distance: the refit
	# distribution should move towards high triggers.
	var fz := Fuzzer.new(PackedStringArray(["jaywalker"]), 40, 3, "cem")
	var jobs := fz.first_jobs()
	var results := []
	for j in jobs:
		var r: Dictionary = j.duplicate()
		r.passed = true
		r.collisions = 1 if j.params.trigger > 30.0 else 0
		r.reached_goal = true
		results.append(r)
	var next := fz.next_jobs(results)
	check(not next.is_empty(), "a second generation")
	var mean := 0.0
	for j in next:
		mean += j.params.trigger
	mean /= next.size()
	check(mean > 30.0, "generation 2 samples high triggers (mean %.1f)" % mean)


func test_shrinking_resets_irrelevant_knobs() -> void:
	# A run "fails" only while trigger > 30: shrinking must keep trigger and
	# reset ped_speed and the globals to their defaults.
	var fz := Fuzzer.new(PackedStringArray(["jaywalker"]), 1, 5)
	fz.do_shrink = true
	var p := {aggressive_share = 0.4, car_count = 70, trigger = 35.0, ped_speed = 2.5}
	var fail := func(params: Dictionary) -> Dictionary:
		var bad: bool = params.trigger > 30.0
		return {scenario = "jaywalker", seed = 9, params = params, passed = not bad, failures = ["x"] if bad else [],
				collisions = 1 if bad else 0, reached_goal = true}
	var first: Dictionary = fail.call(p)
	first.tag = "sample"
	var jobs := fz.next_jobs([first])
	var rounds := 0
	while not jobs.is_empty() and rounds < 10:
		var res := []
		for j in jobs:
			var r: Dictionary = fail.call(j.params)
			r.tag = "shrink"
			r.case = j.case
			res.append(r)
		jobs = fz.next_jobs(res)
		rounds += 1
	check(fz.candidates.size() == 1, "one regression candidate")
	if fz.candidates.size() == 1:
		var c: Dictionary = fz.candidates[0]
		check(c.params.size() == 1 and c.params.has("trigger"), "only the knob that matters is left: %s" % c.params)
