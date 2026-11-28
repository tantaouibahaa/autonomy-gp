extends TestCase


func test_mat_inverse_and_cholesky() -> void:
	var a := [PackedFloat64Array([4, 2, 0.6]), PackedFloat64Array([2, 3, 0.4]), PackedFloat64Array([0.6, 0.4, 2])]
	var i := Mat.mul(a, Mat.inv(a))
	for r in 3:
		for c in 3:
			near(i[r][c], 1.0 if r == c else 0.0, "A A^-1 = I at %d,%d" % [r, c], 1e-9)
	var l := Mat.cholesky(a)
	var back := Mat.mul(l, Mat.t(l))
	for r in 3:
		for c in 3:
			near(back[r][c], a[r][c], "L L^T = A at %d,%d" % [r, c], 1e-9)


func test_hungarian_finds_the_optimum() -> void:
	# Greedy would take 0->0 (1) and then pay 10 for 1->1; optimal is 3 + 2.
	var cost := [PackedFloat64Array([1, 3]), PackedFloat64Array([2, 10])]
	var a := Hungarian.solve(cost)
	check(a[0] == 1 and a[1] == 0, "optimal assignment, got %s" % a)
	# Forbidden entries stay unassigned; extra rows get -1.
	var gated := [PackedFloat64Array([1e9, 1e9]), PackedFloat64Array([5, 1e9]), PackedFloat64Array([1e9, 2])]
	var b := Hungarian.solve(gated)
	check(b[0] == -1 and b[1] == 0 and b[2] == 1, "gating respected, got %s" % b)


func test_box_fit_recovers_a_car_seen_from_one_corner() -> void:
	# The two faces a sensor at the origin sees of a car centred at (10, 5),
	# rotated 30 degrees: centroid of the returns is well off the centre.
	var psi := deg_to_rad(30.0)
	var e1 := Vector2(cos(psi), sin(psi))
	var e2 := Vector2(-sin(psi), cos(psi))
	var c := Vector2(10, 5)
	var pts := []
	for k in 12:
		var u := -2.2 + 4.4 * k / 11.0
		var q := c + e1 * u - e2 * 0.95 # near long side
		pts.append(Vector3(q.x, 0, q.y))
	for k in 6:
		var w := -0.95 + 1.9 * k / 5.0
		var q := c - e1 * 2.2 + e2 * w # near short side
		pts.append(Vector3(q.x, 0, q.y))
	var box := Clustering.fit_box(pts, Vector3.ZERO, 4.4, 1.9)
	check(box.center.distance_to(c) < 0.3, "box centre %s near %s" % [box.center, c])
	near(absf(wrapf(box.heading - psi, -PI / 2, PI / 2)), 0.0, "heading mod PI", 0.08)


func test_clustering_separates_classes_and_objects() -> void:
	var pts := []
	for k in 5:
		pts.append({point = Vector3(k * 0.4, 0, 0), cls = "vehicle"})
	for k in 3:
		pts.append({point = Vector3(10 + k * 0.3, 0, 0), cls = "vehicle"})
	pts.append({point = Vector3(0.5, 0, 0.3), cls = "pedestrian"})
	var dets := Clustering.new().detect(pts, Vector3(0, 0, -10))
	check(dets.size() == 3, "two cars and a pedestrian, got %d" % dets.size())


func test_tracker_estimates_velocity() -> void:
	var tr := Tracker.new()
	var rng := RandomNumberGenerator.new()
	rng.seed = 3
	var dt := 1.0 / 60.0
	var p := Vector3(0, 0, 0)
	var v := Vector3(1.4, 0, -0.5) # a walking pedestrian
	for f in 120:
		p += v * dt
		var noisy := p + Vector3(rng.randfn(0, 0.1), 0, rng.randfn(0, 0.1))
		tr.step([{cls = "pedestrian", pos = noisy, points = [noisy], heading = NAN, length = 0.0, width = 0.0}], dt, f * dt)
	var objs := tr.objects()
	check(objs.size() == 1, "one confirmed track, got %d" % objs.size())
	if objs.size() == 1:
		var o: Dictionary = objs.values()[0]
		check(o.vel.distance_to(v) < 0.3, "velocity %s near %s" % [o.vel, v])
		check(o.pos.distance_to(p) < 0.2, "position %s near %s" % [o.pos, p])


func test_tracker_follows_a_turning_car_with_ctrv() -> void:
	var tr := Tracker.new()
	var rng := RandomNumberGenerator.new()
	rng.seed = 5
	var dt := 1.0 / 60.0
	var speed := 10.0
	var w := 0.4 # rad/s
	var psi := 0.0
	var p := Vector2.ZERO
	for f in 240:
		p += Vector2(cos(psi), sin(psi)) * speed * dt
		psi += w * dt
		var m := Vector3(p.x + rng.randfn(0, 0.2), 0, p.y + rng.randfn(0, 0.2))
		var pts := []
		for k in 8:
			pts.append(m)
		tr.step([{cls = "vehicle", pos = m, points = pts, heading = fposmod(psi + rng.randfn(0, 0.05), PI),
				length = 4.4, width = 1.9}], dt, f * dt)
	var o: Dictionary = tr.objects().values()[0]
	check(o.model == "ctrv", "switched to CTRV")
	near(o.vel.length(), speed, "speed", 0.8)
	near(o.yaw_rate, w, "yaw rate", 0.15)
	check(Vector2(o.pos.x, o.pos.z).distance_to(p) < 0.4, "position")


func test_tracker_drops_one_off_ghosts() -> void:
	var tr := Tracker.new()
	var dt := 1.0 / 60.0
	tr.step([{cls = "unknown", pos = Vector3(5, 0, 5), points = [Vector3(5, 0, 5)], heading = NAN, length = 0.0, width = 0.0}], dt, 0.0)
	for f in 30:
		tr.step([], dt, (f + 1) * dt)
	check(tr.objects().is_empty() and tr.tracks.is_empty(), "a single spurious return never becomes a track")


func test_ekf_converges_and_rejects_outliers() -> void:
	var ekf := PoseEKF.new(7)
	ekf.antenna = 0.0 # this test drives the reference point itself
	ekf.reset(Vector3(0, 0, 0), Vector3(1, 0, 0))
	var rng := RandomNumberGenerator.new()
	rng.seed = 11
	var dt := 1.0 / 60.0
	var p := Vector2.ZERO
	var psi := 0.0
	var max_err := 0.0
	for f in 1200:
		var v := 12.0
		var w := 0.15 * sin(f * dt * 0.5)
		p += Vector2(cos(psi), sin(psi)) * v * dt
		psi += w * dt
		ekf.predict(v * 1.01 + rng.randfn(0, 0.05), w + 0.003 + rng.randfn(0, 0.005), dt)
		if f % 6 == 0:
			var fix := p + Vector2(rng.randfn(0, 0.25), rng.randfn(0, 0.25))
			if f % 240 == 0 and f > 0:
				fix += Vector2(8, 0) # multipath outlier
			ekf.update_gnss(fix)
		if f > 120:
			max_err = maxf(max_err, Vector2(ekf.x[0], ekf.x[1]).distance_to(p))
	check(max_err < 0.6, "position error stays small (max %.2f m)" % max_err)
	check(ekf.rejected >= 3, "outliers gated out (%d)" % ekf.rejected)
	near(ekf.x[3], 0.003, "gyro bias estimated", 0.004)
