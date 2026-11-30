extends TestCase

## The comfort and safety layers added with the "drive like a person" work:
## ACC longitudinal control, the minimum-jerk lane-change blend, curvature-
## continuous junction connectors, the supervisor, crash detection.


func _behaviour() -> Behaviour:
	return Behaviour.new()


func test_acc_is_continuous_in_the_gap() -> void:
	# No jumps: the acceleration changes smoothly as a leader gets closer.
	var b := _behaviour()
	var prev := b.acc(13.0, 14.0, 80.0, 10.0, 3.0, 1.3)
	var worst := 0.0
	var g := 80.0
	while g > 5.0:
		g -= 0.1
		var a := b.acc(13.0, 14.0, g, 10.0, 3.0, 1.3)
		worst = maxf(worst, absf(a - prev))
		prev = a
	check(worst < 0.5, "ACC accel changes by at most 0.5 m/s^2 per 10 cm of gap (got %.2f)" % worst)


func test_acc_cut_in_at_same_speed_is_gentle() -> void:
	# A car cuts in 6 m ahead at our speed: plain IDM would slam the brakes,
	# the ACC model brakes like a calm driver.
	var b := _behaviour()
	var a := b.acc(25.0, 27.0, 6.0, 25.0, 3.0, 1.3)
	check(a < 0.0 and a > -3.5, "comfortable braking for a same-speed cut-in (got %.2f)" % a)


func test_acc_brakes_hard_when_it_must() -> void:
	# Closing at 15 m/s on a standing car 25 m ahead needs > 4.5 m/s^2.
	var b := _behaviour()
	var a := b.acc(15.0, 14.0, 25.0, 0.0, 3.0, 1.3)
	check(a < -4.5, "hard braking when the kinematics demand it (got %.2f)" % a)


func test_acc_bounded_for_zero_gap() -> void:
	var b := _behaviour()
	var a := b.acc(20.0, 25.0, 0.0, 20.0, 3.0, 1.3)
	check(a >= -Behaviour.B_MAX - 2.5, "no absurd decelerations at zero gap (got %.1f)" % a)


func test_lane_change_blend_is_minimum_jerk() -> void:
	# The blend's offset, slope and curvature all vanish at both ends.
	var loc := Localizer.new(null)
	loc._blend = Vector3(3.5, 0, 0)
	loc._blend_from = 0.0
	loc._blend_len = 60.0
	var f := func(x: float) -> float: return loc.blend_at(x).x
	near(f.call(0.0), 3.5, "starts at full offset")
	near(f.call(60.0), 0.0, "ends on the lane")
	var h := 0.01
	near((f.call(h) - f.call(0.0)) / h, 0.0, "zero lateral speed at the start", 1e-3)
	near((f.call(60.0) - f.call(60.0 - h)) / h, 0.0, "zero lateral speed at the end", 1e-3)
	var curv0: float = (f.call(2 * h) - 2 * f.call(h) + f.call(0.0)) / (h * h)
	check(absf(curv0) < 0.01, "zero lateral acceleration at the start (got %.4f)" % curv0)


func test_connectors_have_no_curvature_step() -> void:
	# Curvature ramps up from (nearly) zero at both ends of a turn instead of
	# jumping straight to its full value: compare the ends with the middle.
	var net := (await city()).get_node("TrafficNetwork") as TrafficNetwork
	var worst := 0.0
	for lane in net.lanes:
		if lane.get_meta("turn", "") != "right" and lane.get_meta("turn", "") != "left":
			continue
		var len := net.lane_length(lane)
		var k := func(at: float) -> float:
			var d0: Vector3 = net.sample(lane, at)[1]
			var d1: Vector3 = net.sample(lane, at + 1.0)[1]
			return d0.angle_to(d1)
		var peak := 0.0
		var x := 0.0
		while x < len - 1.0:
			peak = maxf(peak, k.call(x))
			x += 0.5
		var ends := maxf(k.call(0.0), k.call(len - 1.0))
		worst = maxf(worst, ends / maxf(peak, 1e-4))
	# (The old cubic Beziers were at ~97%: full curvature from the first metre.)
	check(worst < 0.6, "curvature at the ends under 60%% of the peak (got %.0f%%)" % (worst * 100.0))


func test_supervisor_stops_a_car_that_left_its_path() -> void:
	var sup := Supervisor.new()
	sup.update(20.0, 0.2, 0.05, false, 1.0 / 60.0)
	check(sup.mode == Supervisor.Mode.NOMINAL, "on the path: nominal")
	sup.update(20.0, 1.8, 0.1, false, 1.0 / 60.0)
	check(sup.mode == Supervisor.Mode.DEGRADED and sup.accel_limit < 0.0, "drifting: slow down")
	sup.update(20.0, 6.0, 0.1, false, 1.0 / 60.0)
	check(sup.mode == Supervisor.Mode.MRM and sup.hazards, "far off: minimal-risk stop with hazards")
	check(sup.accel_limit <= -3.0, "brakes in the MRM")
	var replan := false
	for i in 200:
		replan = sup.update(0.0, 6.0, 0.1, false, 1.0 / 60.0) or replan
	check(replan and sup.mode == Supervisor.Mode.RECOVER, "re-localizes once stopped")


func test_supervisor_reacts_to_a_collision() -> void:
	var sup := Supervisor.new()
	sup.update(15.0, 0.1, 0.0, true, 1.0 / 60.0)
	check(sup.mode == Supervisor.Mode.MRM, "a collision starts an MRM")


func test_obb_overlap() -> void:
	var f := Vector3(0, 0, -1)
	var h := Vector2(2.2, 0.95)
	check(TrafficNetwork._obb_overlap(Vector3.ZERO, f, h, Vector3(0, 0, -4.0), f, h), "nose to tail, overlapping")
	check(not TrafficNetwork._obb_overlap(Vector3.ZERO, f, h, Vector3(0, 0, -4.6), f, h), "nose to tail, 20 cm apart")
	check(not TrafficNetwork._obb_overlap(Vector3.ZERO, f, h, Vector3(2.0, 0, 0), f, h), "side by side, 10 cm apart")
	var r := Vector3(1, 0, 0)
	check(TrafficNetwork._obb_overlap(Vector3.ZERO, f, h, Vector3(2.5, 0, -1.0), r, h), "T-bone")
