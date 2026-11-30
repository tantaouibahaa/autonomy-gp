class_name Fuzzer
extends RefCounted

## Scenario fuzzer. Samples each scenario's knobs (Scenarios.fuzz ranges plus
## the traffic seed), either uniformly or with the cross-entropy method (CEM):
## each generation refits a Gaussian per knob to the worst runs so far, so
## sampling drifts towards failures. Failing cases can then be shrunk: every
## knob is put back to its default, one at a time, and kept there if the run
## still fails, which leaves the knobs that actually matter. Shrunk cases are
## regression candidates (see Scenarios.regressions()).
##
## The fuzzer only produces jobs and digests results; Session runs them.

## Runs per template (for CEM: over all generations).
var budget := 20
var search := "uniform"
var generations := 4
var do_shrink := false
## Most failing cases to shrink per template.
var shrink_max := 3
var templates: PackedStringArray = []
var rng := RandomNumberGenerator.new()

## Every result, tagged "sample" or "shrink".
var results: Array = []
## Shrunk failing cases: {scenario, seed, params, failures}.
var candidates: Array = []

var _gen := 0
var _cem := {} # template -> {k: {mean, std}} (numbers, normalised to 0-1) or {k: {probs}}
var _shrinks: Array = [] # {case, scenario, seed, params, keys, i, failures}


func _init(names: PackedStringArray, runs: int, seed_value: int, mode := "uniform") -> void:
	templates = names
	budget = runs
	search = mode
	rng.seed = seed_value


## The first batch of jobs.
func first_jobs() -> Array:
	_gen = 0
	if search == "cem":
		return _sample_generation()
	var jobs := []
	for t in templates:
		var def := Scenarios.get_def(t)
		for i in budget:
			jobs.append(_job(t, rng.randi_range(1, 99999), Scenarios.sample_params(def, rng)))
	return jobs


## Digest the results of the last batch and return the next one ([] when done).
func next_jobs(batch: Array) -> Array:
	results.append_array(batch)
	if search == "cem" and _gen + 1 < generations:
		_gen += 1
		_refit()
		return _sample_generation()
	if do_shrink:
		if _shrinks.is_empty() and not batch.any(func(r): return r.get("tag") == "shrink"):
			_start_shrinks()
		else:
			_advance_shrinks(batch)
		return _shrink_jobs()
	return []


func _job(t: String, seed_value: int, params: Dictionary, tag := "sample", case := -1) -> Dictionary:
	return {mode = "scenario", scenario = t, seed = seed_value, params = params, laps = 0, tag = tag, case = case}


# --- cross-entropy search ---------------------------------------------------

func _ranges(def: Dictionary) -> Dictionary:
	var r := Scenarios.GLOBAL_FUZZ.duplicate()
	r.merge(def.get("fuzz", {}), true)
	return r


static func _numeric(r: Array) -> bool:
	return r.size() == 2 and typeof(r[0]) in [TYPE_FLOAT, TYPE_INT] and typeof(r[1]) == typeof(r[0]) \
			and (typeof(r[0]) == TYPE_FLOAT or r[1] - r[0] > 1)


func _sample_generation() -> Array:
	var per_gen := ceili(float(budget) / generations)
	var jobs := []
	for t in templates:
		var def := Scenarios.get_def(t)
		var ranges := _ranges(def)
		var dist: Dictionary = _cem.get(t, {})
		for i in per_gen:
			var p := {}
			for k in ranges:
				var r: Array = ranges[k]
				if _numeric(r):
					var x := rng.randf()
					if k in dist:
						x = clampf(rng.randfn(dist[k].mean, dist[k].std), 0.0, 1.0)
					var v: float = lerpf(float(r[0]), float(r[1]), x)
					p[k] = roundi(v) if typeof(r[0]) == TYPE_INT else snappedf(v, 0.01)
				else:
					var choice: Variant = r[rng.randi_range(0, r.size() - 1)]
					if k in dist:
						choice = r[_pick_weighted(dist[k].probs)]
					p[k] = choice
			jobs.append(_job(t, rng.randi_range(1, 99999), p))
	return jobs


func _pick_weighted(probs: Array) -> int:
	var x := rng.randf()
	for i in probs.size():
		x -= probs[i]
		if x <= 0.0:
			return i
	return probs.size() - 1


## Refit each template's sampling distribution to its worst 25% of runs.
func _refit() -> void:
	for t in templates:
		var runs := results.filter(func(r): return r.scenario == t and r.get("tag", "sample") == "sample")
		if runs.size() < 4:
			continue
		runs.sort_custom(func(a, b): return severity(a) > severity(b))
		var elite := runs.slice(0, maxi(2, runs.size() / 4))
		var ranges := _ranges(Scenarios.get_def(t))
		var old: Dictionary = _cem.get(t, {})
		var dist := {}
		for k in ranges:
			var r: Array = ranges[k]
			if _numeric(r):
				var xs := []
				for e in elite:
					xs.append(inverse_lerp(float(r[0]), float(r[1]), float(e.params[k])))
				var mean := 0.0
				for x in xs:
					mean += x
				mean /= xs.size()
				var var_sum := 0.0
				for x in xs:
					var_sum += (x - mean) * (x - mean)
				var sd := sqrt(var_sum / xs.size())
				if k in old: # smooth, so one generation can't collapse the search
					mean = lerpf(old[k].mean, mean, 0.7)
					sd = lerpf(old[k].std, sd, 0.7)
				dist[k] = {mean = mean, std = maxf(sd, 0.06)}
			else:
				var probs := []
				for c in r:
					var n := elite.filter(func(e): return e.params[k] == c).size()
					probs.append((n + 0.5) / (elite.size() + 0.5 * r.size()))
				dist[k] = {probs = probs}
		_cem[t] = dist


# --- shrinking ----------------------------------------------------------------

func _start_shrinks() -> void:
	var case := 0
	for t in templates:
		var failing := results.filter(func(r): return r.scenario == t and not r.passed and r.get("tag", "sample") == "sample")
		failing.sort_custom(func(a, b): return severity(a) > severity(b))
		var defaults := Scenarios.params_of(Scenarios.get_def(t))
		for r in failing.slice(0, shrink_max):
			var keys := []
			for k in r.params:
				if r.params[k] != defaults.get(k):
					keys.append(k)
			_shrinks.append({case = case, scenario = t, seed = r.seed, params = r.params.duplicate(),
					keys = keys, i = 0, failures = r.failures, defaults = defaults})
			case += 1


func _advance_shrinks(batch: Array) -> void:
	for r in batch:
		if r.get("tag") != "shrink":
			continue
		for s in _shrinks:
			if s.case == r.case:
				if not r.passed:
					s.params = r.params.duplicate() # still fails without that knob: keep it at default
					s.failures = r.failures
				s.i += 1


func _shrink_jobs() -> Array:
	var jobs := []
	for s in _shrinks:
		if s.i >= s.keys.size():
			continue
		var p: Dictionary = s.params.duplicate()
		p[s.keys[s.i]] = s.defaults[s.keys[s.i]]
		jobs.append(_job(s.scenario, s.seed, p, "shrink", s.case))
	if jobs.is_empty():
		candidates.clear()
		for s in _shrinks:
			# Only what differs from the defaults is worth writing down.
			var p := {}
			for k in s.params:
				if s.params[k] != s.defaults.get(k):
					p[k] = s.params[k]
			candidates.append({scenario = s.scenario, seed = s.seed, params = p, failures = s.failures})
	return jobs


# --- scoring --------------------------------------------------------------------

## How bad a run was: hard failures dominate, then near misses (a short
## time-to-collision, a close pedestrian, an RSS breach, hard braking).
static func severity(r: Dictionary) -> float:
	var s := 0.0
	s += 100.0 * maxf(r.get("collisions", 0), 0)
	s += 30.0 * maxf(r.get("red_light_violations", 0), 0)
	if not r.get("reached_goal", true):
		s += 20.0
	var ped: float = r.get("min_ped_distance", -1.0)
	if ped >= 0.0:
		s += 50.0 if ped < Scenarios.MIN_PED_DISTANCE else 0.0
		s += 5.0 * maxf(0.0, 3.0 - ped)
	if r.get("lane_dev_max", 0.0) > Scenarios.MAX_LANE_DEVIATION:
		s += 10.0
	var ttc: float = r.get("min_ttc", -1.0)
	if ttc >= 0.0:
		s += 5.0 * maxf(0.0, 3.0 - ttc)
	var rss: float = r.get("rss_min_ratio", -1.0)
	if rss >= 0.0:
		s += 3.0 * maxf(0.0, 1.0 - rss)
	var actor: float = r.get("actor_min_distance", -1.0)
	if actor >= 0.0:
		s += 2.0 * maxf(0.0, 5.0 - actor)
	s += maxf(r.get("max_decel", 0.0), 0.0) / 4.0
	s += 20.0 * minf(maxf(r.get("off_road_time", 0.0), 0.0), 5.0)
	# Comfort: unforced stops and stopping to change lanes are what make a
	# passenger (and everyone behind) nervous.
	s += 2.0 * maxf(r.get("unforced_stops", 0), 0) + 3.0 * maxf(r.get("lane_change_stops", 0), 0)
	s += maxf(r.get("lat_accel_max", 0.0) - 3.0, 0.0) * 2.0
	return snappedf(s, 0.01)


## Failure categories of a run.
static func categories(r: Dictionary) -> Array:
	var out := []
	for f in r.get("failures", []):
		if "collision" in f:
			out.append("collision")
		elif "pedestrian" in f:
			out.append("pedestrian_too_close")
		elif "red-light" in f:
			out.append("red_light")
		elif "lane deviation" in f:
			out.append("lane_deviation")
		elif "off road" in f:
			out.append("off_road")
		elif "goal" in f or "watchdog" in f:
			out.append("did_not_finish")
	return out


## Per-template summary of the sampled (not shrink) runs.
func summary() -> Dictionary:
	var out := {}
	for t in templates:
		var runs := results.filter(func(r): return r.scenario == t and r.get("tag", "sample") == "sample")
		var failed := runs.filter(func(r): return not r.passed)
		var by := {}
		for r in failed:
			for c in categories(r):
				by[c] = by.get(c, 0) + 1
		runs.sort_custom(func(a, b): return severity(a) > severity(b))
		var worst := []
		for r in runs.slice(0, 5):
			worst.append({seed = r.seed, params = r.params, severity = severity(r), passed = r.passed, failures = r.failures})
		var sev := 0.0
		for r in runs:
			sev += severity(r)
		out[t] = {
			runs = runs.size(),
			failed = failed.size(),
			failures_per_1000 = roundi(1000.0 * failed.size() / maxf(runs.size(), 1)),
			mean_severity = snappedf(sev / maxf(runs.size(), 1), 0.01),
			by_failure = by,
			worst = worst,
		}
	return out
