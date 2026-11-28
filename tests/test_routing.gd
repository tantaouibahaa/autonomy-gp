extends TestCase


func test_every_scenario_has_a_connected_route() -> void:
	var c: Node3D = await city()
	var net := c.get_node("TrafficNetwork") as TrafficNetwork
	var planner := RoutePlanner.new(net)
	for def in Scenarios.ALL:
		var start := c.get_node(def.start[0]) as RoadLane
		var goal := c.get_node(def.goal[0]) as RoadLane
		var steps := planner.plan(start, def.start[1], goal, def.goal[1])
		check(not steps.is_empty(), "%s: no route" % def.name)
		for i in range(1, steps.size()):
			var prev: RoadLane = steps[i - 1].lane
			var lane: RoadLane = steps[i].lane
			if steps[i].kind == "next":
				var ok := net.successors(prev).any(func(s): return s.lane == lane)
				check(ok, "%s: step %d is not a successor" % [def.name, i])
			else:
				var ok := net.neighbours(prev).any(func(n): return n.lane == lane)
				check(ok, "%s: step %d is not a neighbour lane" % [def.name, i])


func test_route_tail_is_optimal() -> void:
	# Optimal substructure: re-planning from halfway along the route can't
	# find a shorter way to the goal than the rest of the route.
	var c: Node3D = await city()
	var net := c.get_node("TrafficNetwork") as TrafficNetwork
	var planner := RoutePlanner.new(net)
	var def: Dictionary = Scenarios.get_def("cross_town")
	var start := c.get_node(def.start[0]) as RoadLane
	var goal := c.get_node(def.goal[0]) as RoadLane
	var steps := planner.plan(start, def.start[1], goal, def.goal[1])
	var full := planner.route_length(steps, def.goal[1])
	var mid: Dictionary = steps[steps.size() / 2]
	var tail := planner.plan(mid.lane, mid.entry, goal, def.goal[1])
	var head := 0.0
	for i in steps.size() / 2:
		if i + 1 < steps.size() and steps[i + 1].kind == "change":
			continue
		head += net.lane_length(steps[i].lane) - steps[i].entry
	check(planner.route_length(tail, def.goal[1]) <= full - head + 1.0, "optimal substructure")


func test_ref_path_projection() -> void:
	var p := RefPath.new()
	for i in 30:
		p.pts.append(Vector3(0, 0, i))
		p.dirs.append(Vector3(0, 0, 1))
		p.s.append(float(i))
	var pr := p.project(Vector3(1.5, 0, 10.4))
	near(pr.lateral, 1.5, "lateral distance")
	near(pr.s, 10.4, "along-path distance")
