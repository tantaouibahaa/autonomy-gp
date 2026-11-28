class_name PolicyFeatures
extends RefCounted

## Observation for the learned longitudinal policy, built from the same world
## model the rule-based speed planner uses: the car's own state and the
## nearest few speed constraints along the planned path (signals, yields,
## goal, things in or entering the corridor, occlusions). The policy then
## replaces "pick the tightest constraint + PID" with one network that maps
## this to an acceleration.

const MAX_CONS := 3
const KINDS := ["vehicle", "pedestrian", "obstacle", "stop", "occlusion"]
const SIZE := 3 + MAX_CONS * (3 + 5)


static func kind_index(kind: String) -> int:
	match kind:
		"vehicle":
			return 0
		"pedestrian":
			return 1
		"obstacle":
			return 2
		"occlusion":
			return 4
	return 3 # light, yield, goal, end


static func build(v: float, cruise: float, accel_now: float, constraints: Array, comfort_decel: float) -> PackedFloat32Array:
	var f := PackedFloat32Array()
	f.resize(SIZE)
	f[0] = v / 30.0
	f[1] = minf(cruise, 40.0) / 30.0
	f[2] = accel_now / 5.0
	var cons := constraints.filter(func(c): return c.s < 150.0)
	cons.sort_custom(func(a, b): return _allowed(a, comfort_decel) < _allowed(b, comfort_decel))
	for k in MAX_CONS:
		var base := 3 + k * 8
		if k >= cons.size():
			f[base] = 1.5 # nothing: far away, no limit
			f[base + 1] = minf(cruise, 40.0) / 30.0
			f[base + 2] = minf(cruise, 40.0) / 30.0
			continue
		var c: Dictionary = cons[k]
		f[base] = clampf(c.s / 100.0, -0.2, 1.5)
		f[base + 1] = c.v_end / 30.0
		f[base + 2] = minf(_allowed(c, comfort_decel), 40.0) / 30.0
		f[base + 3 + kind_index(c.kind)] = 1.0
	return f


## Speed allowed now by a constraint at comfortable braking.
static func _allowed(c: Dictionary, b: float) -> float:
	if c.s > 0.0:
		return sqrt(c.v_end * c.v_end + 2.0 * b * c.s)
	return c.v_end * clampf(1.0 + c.s / 8.0, 0.0, 1.0)
