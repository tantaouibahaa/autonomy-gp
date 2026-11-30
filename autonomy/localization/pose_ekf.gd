class_name PoseEKF
extends RefCounted

## Extended Kalman filter for the car's pose in the ground plane.
##
## State x = [px, pz, psi, b]: the *rear axle* position, heading (forward =
## (cos psi, sin psi) in (x, z)) and the gyro's bias. The rear axle is the
## point that moves along the heading (kinematic bicycle: no sideslip there);
## the car's centre slides sideways in a tight turn, and propagating it along
## the heading would make the filter blame the gyro. Standing still, a
## zero-velocity update holds the pose and learns the gyro bias instead. Prediction runs on wheel
## odometry (speed) and the gyro (yaw rate, biased) every physics frame; GNSS
## fixes of the antenna, at the car's centre `antenna` m ahead of the axle,
## correct it at `gnss_rate` Hz (the lever arm also makes heading observable).
## Fixes whose innovation fails a chi-square gate (multipath outliers) are
## rejected; after a second of nothing but rejections the position
## uncertainty is opened up again, so a filter that has drifted can recover.
##
## The simulated sensors (see sense()) read the true body motion and add
## noise: a scale error and white noise on the wheel speed, white noise and a
## slowly drifting bias on the gyro, white noise and occasional outliers on
## GNSS.

## Sensor noise.
var odo_scale_error := 0.01
var odo_noise := 0.05
var gyro_noise := 0.005
var gyro_bias_walk := 0.0005
var gnss_noise := 0.25
var gnss_rate := 10.0
var gnss_outlier_rate := 0.01
var gnss_outlier_size := 6.0
## Chi-square, 2 dof, 99.9 %.
var gate := 13.8
## Distance from the rear axle to the car's centre (the GNSS antenna), m.
var antenna := 0.99
var _rejected_in_a_row := 0

var x := PackedFloat64Array([0, 0, 0, 0])
var P: Array = Mat.diag([1.0, 1.0, 0.05, 1e-4])
var initialized := false
## Measured speed along the car's heading (wheel odometry), m/s.
var speed := 0.0
## Fixes accepted and rejected, for the metrics.
var fixes := 0
var rejected := 0

var _rng := RandomNumberGenerator.new()
var _true_bias := 0.0
var _scale := 1.0
var _gnss_timer := 0.0


func _init(seed_value := 0) -> void:
	_rng.seed = seed_value
	_scale = 1.0 + _rng.randfn(0.0, odo_scale_error)
	_true_bias = _rng.randfn(0.0, 0.002)


## Open up the covariance after something odometry can't see (a collision,
## a slide), so the next GNSS fixes pull the estimate back instead of being
## gated out as outliers.
func inflate(pos_var := 4.0, heading_var := 0.1) -> void:
	P[0][0] += pos_var
	P[1][1] += pos_var
	P[2][2] += heading_var
	_rejected_in_a_row = 0


## Start at a known pose (e.g. the first fix, with heading from the map).
func reset(pos: Vector3, fwd: Vector3) -> void:
	var rear := pos - fwd.normalized() * antenna
	x = PackedFloat64Array([rear.x, rear.z, atan2(fwd.z, fwd.x), 0.0])
	P = Mat.diag([gnss_noise * gnss_noise, gnss_noise * gnss_noise, 0.01, 1e-4])
	initialized = true


## The car's centre.
func pos(y := 0.0) -> Vector3:
	return Vector3(x[0] + antenna * cos(x[2]), y, x[1] + antenna * sin(x[2]))


func fwd() -> Vector3:
	return Vector3(cos(x[2]), 0.0, sin(x[2]))


## Simulate the sensors from the true body and run one filter step.
func sense(body: RigidBody3D, dt: float) -> void:
	var f := body.global_basis.z
	var v_true := body.linear_velocity.dot(f)
	if not initialized:
		reset(body.global_position, f)
	var v_odo := v_true * _scale + _rng.randfn(0.0, odo_noise)
	_true_bias += _rng.randfn(0.0, gyro_bias_walk) * sqrt(dt)
	# Rotating about +Y turns +X towards -Z, so psi (from +X towards +Z) falls.
	var w_gyro := -body.angular_velocity.y + _true_bias + _rng.randfn(0.0, gyro_noise)
	predict(v_odo, w_gyro, dt)
	_gnss_timer -= dt
	if _gnss_timer <= 0.0:
		_gnss_timer += 1.0 / gnss_rate
		var p := body.global_position
		var fix := Vector2(p.x + _rng.randfn(0.0, gnss_noise), p.z + _rng.randfn(0.0, gnss_noise))
		if _rng.randf() < gnss_outlier_rate:
			fix += Vector2.from_angle(_rng.randf() * TAU) * gnss_outlier_size
		update_gnss(fix)


func predict(v: float, w_meas: float, dt: float) -> void:
	speed = v
	if absf(v) < 0.03:
		_zero_velocity_update(w_meas, dt)
		return
	var psi := x[2]
	var w := w_meas - x[3]
	x[0] += v * cos(psi) * dt
	x[1] += v * sin(psi) * dt
	x[2] = wrapf(psi + w * dt, -PI, PI)
	var F := Mat.eye(4)
	F[0][2] = -v * sin(psi) * dt
	F[1][2] = v * cos(psi) * dt
	F[2][3] = -dt
	# Noise enters through the measured speed and yaw rate, and the bias walk.
	var sv := odo_noise + odo_scale_error * absf(v)
	var G := [PackedFloat64Array([cos(psi) * dt, 0]), PackedFloat64Array([sin(psi) * dt, 0]),
			PackedFloat64Array([0, dt]), PackedFloat64Array([0, 0])]
	var Q := Mat.mul(Mat.mul(G, Mat.diag([sv * sv, gyro_noise * gyro_noise])), Mat.t(G))
	Q[3][3] += gyro_bias_walk * gyro_bias_walk * dt
	P = Mat.sym(Mat.add(Mat.mul(Mat.mul(F, P), Mat.t(F)), Q))


## Standing still (ZUPT): the car isn't turning, so the gyro reads its own
## bias; use that as a measurement of b and don't let noise rotate the pose.
func _zero_velocity_update(w_meas: float, dt: float) -> void:
	P[3][3] += gyro_bias_walk * gyro_bias_walk * dt
	var r := gyro_noise * gyro_noise * 50.0 # one noisy sample per frame
	var k: float = P[3][3] / (P[3][3] + r)
	x[3] += k * (w_meas - x[3])
	P[3][3] *= 1.0 - k


## Fold in a fix (x, z) of the antenna. Returns false if it was gated out.
func update_gnss(fix: Vector2) -> bool:
	var c := cos(x[2])
	var s := sin(x[2])
	var y := Vector2(fix.x - (x[0] + antenna * c), fix.y - (x[1] + antenna * s))
	# h(x) = rear + antenna * (cos psi, sin psi)
	var H := [PackedFloat64Array([1, 0, -antenna * s, 0]), PackedFloat64Array([0, 1, antenna * c, 0])]
	var PHt := Mat.mul(P, Mat.t(H))
	var S := Mat.add(Mat.mul(H, PHt), Mat.eye(2, gnss_noise * gnss_noise))
	var Si := Mat.inv2(S)
	var m2: float = y.x * (Si[0][0] * y.x + Si[0][1] * y.y) + y.y * (Si[1][0] * y.x + Si[1][1] * y.y)
	if m2 > gate:
		rejected += 1
		_rejected_in_a_row += 1
		if _rejected_in_a_row > int(gnss_rate):
			# Lost: trust the next fixes again rather than gating them all out.
			P[0][0] += 4.0
			P[1][1] += 4.0
			P[2][2] += 0.05
			_rejected_in_a_row = 0
		return false
	_rejected_in_a_row = 0
	var K := Mat.mul(PHt, Si)
	for i in 4:
		x[i] += K[i][0] * y.x + K[i][1] * y.y
	x[2] = wrapf(x[2], -PI, PI)
	P = Mat.sym(Mat.add(P, Mat.mul(K, Mat.mul(H, P)), -1.0))
	fixes += 1
	return true
