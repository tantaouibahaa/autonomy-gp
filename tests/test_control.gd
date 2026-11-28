extends TestCase


func test_pid_proportional_first_step() -> void:
	var pid := PID.new(2.0, 0.0, 0.0)
	near(pid.step(1.5, 0.1), 3.0, "P term")


func test_pid_integral_is_clamped() -> void:
	var pid := PID.new(0.0, 1.0, 0.0, 2.0)
	for i in 100:
		pid.step(10.0, 0.1)
	near(pid.step(10.0, 0.1), 2.0, "integral held at i_limit")
	pid.reset()
	near(pid.step(0.0, 0.1), 0.0, "reset clears the integral")


func test_pid_derivative() -> void:
	var pid := PID.new(0.0, 0.0, 1.0)
	near(pid.step(1.0, 0.1), 0.0, "no derivative on the first step")
	near(pid.step(2.0, 0.1), 10.0, "d(error)/dt")


func _straight_path(lateral := 0.0) -> RefPath:
	var p := RefPath.new()
	for i in 60:
		p.pts.append(Vector3(lateral, 0, i))
		p.dirs.append(Vector3(0, 0, 1))
		p.s.append(float(i))
		p.vmax.append(10.0)
	p.length = 59.0
	return p


func test_pure_pursuit_straight_is_zero() -> void:
	var pp := PurePursuit.new()
	near(pp.steer(Vector3.ZERO, Vector3(0, 0, 1), 10.0, _straight_path(), 0.0), 0.0, "on the line")


func test_pure_pursuit_steers_toward_path() -> void:
	var pp := PurePursuit.new()
	var left := pp.steer(Vector3.ZERO, Vector3(0, 0, 1), 10.0, _straight_path(2.0), 0.0)
	var right := pp.steer(Vector3.ZERO, Vector3(0, 0, 1), 10.0, _straight_path(-2.0), 0.0)
	check(signf(left) == -signf(right) and left != 0.0, "opposite offsets steer opposite ways")
	near(left, -right, "symmetric")
	# delta = atan(2 L sin(alpha) / Ld)
	var ld := pp.lookahead(10.0)
	var to := Vector3(2.0, 0, ld)
	var alpha := atan2(2.0, ld)
	near(absf(left), atan2(2.0 * pp.wheelbase * sin(alpha), to.length()), "pure pursuit formula", 0.02)
