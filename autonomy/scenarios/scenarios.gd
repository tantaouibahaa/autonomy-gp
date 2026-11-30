class_name Scenarios
extends RefCounted

## The scripted test scenarios. Lane paths are relative to the city scene
## (node_3d.tscn). Every scenario runs in the full living city: NPC traffic,
## pedestrians (including random jaywalkers), signals on their normal cycle.
## A scenario passes when the car reaches its goal in time with no collision,
## no red-light violation, at least MIN_PED_DISTANCE from every pedestrian and
## within MAX_LANE_DEVIATION of its reference path.
##
## `params` are the scenario's knobs (ScenarioDirector reads them) and `fuzz`
## the range the fuzzer samples each one from: [lo, hi] floats, or an Array
## of choices. GLOBAL_FUZZ applies to every scenario.

const MIN_PED_DISTANCE := 1.0
## Cases the fuzzer found, shrunk to the knobs that matter. Each is
## {id, scenario, seed, params, expect: "fail" (still open) or "pass" (fixed,
## must keep passing), found, failures}.
const REGRESSIONS_PATH := "res://autonomy/scenarios/regressions.json"
const MAX_LANE_DEVIATION := 1.5
## Seconds the car may spend more than 2.5 m from every lane.
const MAX_OFF_ROAD_TIME := 1.0

## Knobs every scenario has: the traffic mix and how much traffic.
const GLOBAL_PARAMS := {aggressive_share = 0.15, car_count = 50}
const GLOBAL_FUZZ := {aggressive_share = [0.0, 0.5], car_count = [30, 80]}

const ALL := [
	{
		name = "red_light",
		title = "Red light",
		description = "Approach a signalised T-junction that turns red ahead of the car; stop at the line, wait for green, continue.",
		start = ["RoadManager/Street_S/RP_001/pR0_nR0", 2.0],
		goal = ["RoadManager/Corner_SE/RP_003/pF0_nF0", 30.0],
		time_limit = 90.0,
		params = {green_left = 2.5},
		fuzz = {green_left = [0.3, 8.0]},
	},
	{
		name = "jaywalker",
		title = "Jaywalker",
		description = "A pedestrian steps off the kerb mid-block, right in front of the car; brake, let them cross, carry on.",
		start = ["RoadManager/Cross_S1/RP_001/pR1_nR1", 2.0],
		goal = ["RoadManager/Cross_S2/RP_001/pR1_nR1", 30.0],
		time_limit = 120.0,
		params = {trigger = 28.0, ped_speed = 1.5},
		fuzz = {trigger = [12.0, 40.0], ped_speed = [1.0, 2.8]},
	},
	{
		name = "road_works",
		title = "Road works",
		description = "Cones and barriers close the right lane; change lanes around them, then turn left at the T-junction.",
		start = ["RoadManager/Ave_W2/RP_001/pR1_nR1", 20.0],
		goal = ["RoadManager/Street_S/RP_001/pR0_nR0", 40.0],
		time_limit = 120.0,
	},
	{
		name = "roundabout",
		title = "Roundabout",
		description = "Enter the roundabout from the west, yielding to circulating traffic, and leave by the north exit.",
		start = ["RoadManager/Cross_N2/RP_001/pR0_nR0", 4.0],
		goal = ["RoadManager/Ave_E1/RP_001/pF0_nF0", 35.0],
		time_limit = 120.0,
		params = {npc_shift = 0.0},
		fuzz = {npc_shift = [-12.0, 12.0]},
	},
	{
		name = "highway_merge",
		title = "Highway merge",
		description = "Take the on-ramp and merge into the highway's right lane between fast traffic, then cruise at 100 km/h.",
		start = ["RoadManager/Ramp_Connector/RP_001/pF0_nF0", 4.0],
		goal = ["RoadManager/HW_Loop/RP_001/pR2_nR2", 220.0],
		time_limit = 120.0,
		params = {npc_start = 20.0, npc_spacing = 30.0},
		fuzz = {npc_start = [0.0, 40.0], npc_spacing = [16.0, 45.0]},
	},
	{
		name = "cross_town",
		title = "Cross-town route",
		description = "A* route from the south-west of the city to the north-east: several signals, turns and live traffic.",
		start = ["RoadManager/Street_W/RP_001/pR0_nR0", 4.0],
		goal = ["RoadManager/Corner_NE/RP_003/pF0_nF0", 25.0],
		time_limit = 300.0,
	},
	{
		name = "cut_in",
		title = "Cut-in",
		description = "On the highway a faster, aggressive driver overtakes in the next lane, cuts in just ahead of the car and brakes.",
		start = ["RoadManager/HW_Loop/RP_004/pR1_nR1", 510.0],
		goal = ["RoadManager/HW_Loop/RP_005/pR1_nR1", 60.0],
		time_limit = 80.0,
		params = {cut_gap = 6.0, slow = 0.7, cutter_factor = 1.1},
		fuzz = {cut_gap = [2.0, 14.0], slow = [0.4, 1.0], cutter_factor = [1.02, 1.2]},
	},
	{
		name = "lead_brake",
		title = "Lead car brakes hard",
		description = "Following a car at highway speed when it brakes hard to a stop, waits, and drives on.",
		start = ["RoadManager/HW_Loop/RP_004/pR1_nR1", 510.0],
		goal = ["RoadManager/HW_Loop/RP_005/pR1_nR1", 60.0],
		time_limit = 80.0,
		params = {decel = 7.0, trigger_time = 13.0, hold = 3.0, lead_factor = 0.9},
		fuzz = {decel = [3.0, 9.0], trigger_time = [8.0, 18.0], hold = [0.0, 6.0], lead_factor = [0.7, 1.0]},
	},
	{
		name = "red_runner",
		title = "Red-light runner",
		description = "The car has a green light; a car from the side road runs its red and turns left across its path.",
		start = ["RoadManager/Street_S/RP_001/pR0_nR0", 2.0],
		goal = ["RoadManager/Corner_SE/RP_003/pF0_nF0", 30.0],
		time_limit = 90.0,
		params = {dt = 0.0, runner_speed = 13.0},
		fuzz = {dt = [-1.5, 2.5], runner_speed = [8.0, 17.0]},
	},
	{
		name = "occluded_ped",
		title = "Pedestrian behind a parked car",
		description = "A pedestrian steps out from behind a parked car into the car's lane, hidden until the last moment.",
		start = ["RoadManager/Corner_SW/RP_001/pF0_nF0", 12.0],
		goal = ["RoadManager/Corner_SE/RP_003/pF0_nF0", 30.0],
		time_limit = 90.0,
		params = {trigger = 20.0, ped_speed = 2.2},
		fuzz = {trigger = [8.0, 35.0], ped_speed = [1.2, 3.2]},
	},
	{
		name = "stalled_car",
		title = "Stalled car round a bend",
		description = "A broken-down car blocks the lane just past a bend; stop in time, then pass it in the other lane.",
		start = ["RoadManager/Corner_NW/RP_001/pR0_nR0", 5.0],
		goal = ["RoadManager/Corner_NW/RP_003/pR0_nR0", 30.0],
		time_limit = 90.0,
		params = {stall_at = 45.0},
		fuzz = {stall_at = [15.0, 60.0]},
	},
]


static func names() -> PackedStringArray:
	var out := PackedStringArray()
	for s in ALL:
		out.append(s.name)
	return out


static func get_def(scenario_name: String) -> Dictionary:
	for s in ALL:
		if s.name == scenario_name:
			return s
	return {}


## The scenario's parameters with `overrides` applied (globals included).
static func params_of(def: Dictionary, overrides := {}) -> Dictionary:
	var p := GLOBAL_PARAMS.duplicate()
	p.merge(def.get("params", {}), true)
	p.merge(overrides, true)
	return p


## Random parameters for `def` from its fuzz ranges, using `rng`.
static func sample_params(def: Dictionary, rng: RandomNumberGenerator) -> Dictionary:
	var ranges := GLOBAL_FUZZ.duplicate()
	ranges.merge(def.get("fuzz", {}), true)
	var out := {}
	for k in ranges:
		var r: Array = ranges[k]
		if r.size() == 2 and typeof(r[0]) == TYPE_FLOAT:
			out[k] = snappedf(rng.randf_range(r[0], r[1]), 0.01)
		elif r.size() == 2 and typeof(r[0]) == TYPE_INT and k == "car_count":
			out[k] = rng.randi_range(r[0], r[1])
		else:
			out[k] = r[rng.randi_range(0, r.size() - 1)]
	return out


static func regressions() -> Array:
	if not FileAccess.file_exists(REGRESSIONS_PATH):
		return []
	var parsed: Variant = JSON.parse_string(FileAccess.get_file_as_string(REGRESSIONS_PATH))
	if not parsed is Array:
		return []
	for c in parsed:
		c.seed = int(c.seed)
		var p: Dictionary = c.params
		if p.has("car_count"):
			p.car_count = int(p.car_count)
	return parsed


## Append fuzzer findings as open regression cases (skipping duplicates).
static func add_regressions(found: Array, label: String) -> void:
	var cases := regressions()
	for c in found:
		var dup := cases.any(func(x): return x.scenario == c.scenario and x.seed == c.seed \
				and JSON.stringify(x.params) == JSON.stringify(c.params))
		if dup:
			continue
		var n := cases.filter(func(x): return x.scenario == c.scenario).size() + 1
		cases.append({id = "%s-%d" % [c.scenario, n], scenario = c.scenario, seed = c.seed,
				params = c.params, expect = "fail", found = label, failures = c.failures})
	var f := FileAccess.open(REGRESSIONS_PATH, FileAccess.WRITE)
	f.store_string(JSON.stringify(cases, "  ", false))
	f.close()
