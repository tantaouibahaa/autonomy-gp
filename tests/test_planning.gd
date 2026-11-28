extends TestCase


func test_quintic_boundary_conditions() -> void:
	var d0 := 0.3
	var d0p := 0.05
	var d_end := -1.2
	var s_end := 25.0
	near(FrenetPlanner.quintic(d0, d0p, d_end, s_end, 0.0), d0, "starts at d0")
	near(FrenetPlanner.quintic(d0, d0p, d_end, s_end, s_end), d_end, "ends at d_end")
	near(FrenetPlanner.quintic(d0, d0p, d_end, s_end, s_end + 10.0), d_end, "holds d_end")
	var h := 1e-3
	var slope0 := (FrenetPlanner.quintic(d0, d0p, d_end, s_end, h) - d0) / h
	near(slope0, d0p, "initial slope", 1e-3)
	var slope_end := (FrenetPlanner.quintic(d0, d0p, d_end, s_end, s_end) - FrenetPlanner.quintic(d0, d0p, d_end, s_end, s_end - h)) / h
	near(slope_end, 0.0, "arrives parallel", 1e-3)


func _straight_path(n := 120) -> RefPath:
	var p := RefPath.new()
	for i in n:
		p.pts.append(Vector3(0, 0, i - 4))
		p.dirs.append(Vector3(0, 0, 1))
		p.s.append(float(i - 4))
		p.vmax.append(13.0)
	p.length = n - 5.0
	return p


func test_frenet_nudges_around_a_cone_partly_in_the_lane() -> void:
	var fp := FrenetPlanner.new()
	var path := _straight_path()
	# A cone 30 m ahead, 1.0 m right of the centre line (+X is left here).
	var cone := {id = 1, cls = "obstacle", pos = Vector3(-1.0, 0, 30), vel = Vector3.ZERO,
			points = [Vector3(-1.0, 0, 30), Vector3(-0.8, 0, 30)]}
	var obstacles := fp._relevant(path, {1: cone}, null, Vector3.ZERO, 10.0)
	var best_d := 0.0
	var best_cost := INF
	for d in FrenetPlanner.NUDGES:
		var c := fp._evaluate(path, obstacles, 0.0, 0.0, d, 25.0, 10.0)
		var cost: float = c.cost + fp.w_offset * absf(d)
		if cost < best_cost:
			best_cost = cost
			best_d = d
	check(best_d > 0.0, "steers left, away from the cone (chose %.2f)" % best_d)
	var centre := fp._evaluate(path, obstacles, 0.0, 0.0, 0.0, 25.0, 10.0)
	check(centre.blocked_at < FrenetPlanner.REACH, "the centre line hits the cone")


func test_prediction_follows_the_lane_and_flags_cut_ins() -> void:
	var c: Node3D = await city()
	var net := c.get_node("TrafficNetwork") as TrafficNetwork
	var pred := Prediction.new(net)
	# A car in the middle lane of the long highway straight, heading along it.
	var lane := c.get_node("RoadManager/HW_Loop/RP_004/pR1_nR1") as RoadLane
	var sp: Array = net.sample(lane, 300.0)
	var dir: Vector3 = sp[1]
	var left := Vector3(dir.z, 0, -dir.x)
	pred.update({7: {id = 7, cls = "vehicle", pos = sp[0], vel = dir * 25.0, yaw_rate = 0.0}})
	var hyps := pred.of(7)
	var lane_h := hyps.filter(func(h): return h.kind == "lane")
	check(not lane_h.is_empty(), "a lane-following hypothesis")
	if not lane_h.is_empty():
		var end: Vector3 = lane_h[0].pts[-1]
		var on := net.sample(lane, 300.0 + 25.0 * Prediction.HORIZON)[0] as Vector3
		check(end.distance_to(on) < 2.0, "ends where the lane goes")
	# Same car drifting left at 1 m/s, already 0.8 m off centre.
	pred.update({7: {id = 7, cls = "vehicle", pos = sp[0] + left * 0.8, vel = dir * 25.0 + left * 1.0, yaw_rate = 0.0}})
	var ch := pred.of(7).filter(func(h): return h.kind == "lane_change")
	check(not ch.is_empty() and ch[0].prob > 0.5, "a likely lane change")
	var total := 0.0
	for h in pred.of(7):
		total += h.prob
	near(total, 1.0, "probabilities sum to one", 1e-3)
