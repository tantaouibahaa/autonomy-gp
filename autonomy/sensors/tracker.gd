class_name Tracker
extends RefCounted

## Multi-object tracker: detections in, tracks with velocities out.
##
## Each frame:
##   1. predict every track forward (Kalman / unscented Kalman filter);
##   2. gate detections by Mahalanobis distance (chi-square, 2 dof) and
##      assign them to tracks with the Hungarian algorithm (global nearest
##      neighbour, cost = squared Mahalanobis distance);
##   3. update matched tracks; start a tentative track for every unmatched
##      detection; coast unmatched tracks on their prediction;
##   4. confirm tracks after CONFIRM_HITS hits, drop them after a while unseen.
##
## Motion models: pedestrians and static things use constant velocity (CV,
## linear KF). Vehicles start on CV and switch to constant turn rate and
## velocity (CTRV, UKF) once they move, so a turning car's prediction curves.
## The L-shape box heading of a vehicle detection is fused as a measurement of
## the CTRV yaw (it is ambiguous by 180 degrees, so the residual is taken mod PI).
##
## Heading convention: psi measured in the ground plane so that a car moving
## at speed v has velocity (v cos psi, v sin psi) in (x, z).

const CONFIRM_HITS := 3
## Chi-square, 2 dof, 99.9 %.
const GATE := 13.8
const MAX_JUMP := 4.0

## Position measurement noise (m) and white-noise acceleration (m/s^2) per class.
## The noise grows with the size of what was seen (see _r()): the centre of a
## partial view of a big object jumps around as different parts are hit.
const R_POS := {vehicle = 0.35, pedestrian = 0.15, obstacle = 0.15, unknown = 0.3}
## (Pedestrians: high, so a step off the kerb shows up in the velocity fast.)
const Q_ACCEL := {vehicle = 4.0, pedestrian = 4.0, obstacle = 0.3, unknown = 2.0}
const CTRV_Q_ACCEL := 3.0
const CTRV_Q_YAWACC := 1.2
const R_HEADING := 0.15
## Vehicles switch to CTRV above this speed (m/s), after this age (s).
const CTRV_SPEED := 2.0
const CTRV_AGE := 0.3

## Seconds a confirmed (tentative) track survives without a detection.
var forget_after := 0.8
var forget_tentative := 0.2


class Track:
	var id := 0
	var cls := ""
	var model := "cv" # "cv": [px, pz, vx, vz]; "ctrv": [px, pz, v, psi, psidot]
	var x := PackedFloat64Array()
	var P: Array = []
	var hits := 0
	var age := 0.0
	var unseen := 0.0
	var confirmed := false
	var points: Array = []
	var length := 0.0
	var width := 0.0
	var box_heading := NAN
	var last_seen := 0.0
	## Largest extent seen recently (m): the track's footprint.
	var extent := 0.0
	## Seconds it has been (nearly) standing still.
	var still := 0.0

	func pos() -> Vector2:
		return Vector2(x[0], x[1])

	func vel() -> Vector2:
		if model == "ctrv":
			return Vector2(cos(x[3]), sin(x[3])) * x[2]
		return Vector2(x[2], x[3])

	func pos_cov() -> Array:
		return [PackedFloat64Array([P[0][0], P[0][1]]), PackedFloat64Array([P[1][0], P[1][1]])]


var tracks: Array = []
var _next_id := 1


## Advance all tracks by `dt` and fold in this frame's detections
## (Clustering.detect() output). `now` is the perception clock; with
## `clustering` and `sensor` given, fragments of one tracked object are
## merged first.
func step(detections: Array, dt: float, now: float, clustering: Clustering = null, sensor := Vector3.ZERO) -> void:
	var t0 := Prof.begin()
	for tr in tracks:
		_predict(tr, dt)
		tr.age += dt
		tr.unseen += dt
		tr.still = tr.still + dt if tr.vel().length() < 0.4 else 0.0
	Prof.end("trk.predict", t0)
	t0 = Prof.begin()
	if clustering:
		detections = _merge_fragments(detections, clustering, sensor)
	Prof.end("trk.fragments", t0)
	t0 = Prof.begin()
	var assign := _associate(detections)
	Prof.end("trk.associate", t0)
	t0 = Prof.begin()
	var used := {}
	for i in tracks.size():
		var j := assign[i]
		if j < 0:
			continue
		used[j] = true
		_update(tracks[i], detections[j], now)
	for j in detections.size():
		if not j in used:
			tracks.append(_new_track(detections[j], now))
	Prof.end("trk.update", t0)
	t0 = Prof.begin()
	_merge_duplicates()
	Prof.end("trk.duplicates", t0)
	# Coast unseen tracks' points along with them; drop stale tracks.
	var keep := []
	for tr in tracks:
		if tr.unseen > 0.0 and tr.last_seen < now:
			var v: Vector2 = tr.vel() * dt
			var shifted := []
			for p in tr.points:
				shifted.append(p + Vector3(v.x, 0.0, v.y))
			tr.points = shifted
		var limit := forget_after if tr.confirmed else forget_tentative
		if tr.unseen <= limit:
			keep.append(tr)
	tracks = keep


## A sparse lidar breaks a big object far away into several clusters. Every
## group of same-class detections that lies inside one confirmed track's
## footprint (and no other's) becomes a single detection.
func _merge_fragments(dets: Array, clustering: Clustering, sensor: Vector3) -> Array:
	var owner := PackedInt32Array()
	owner.resize(dets.size())
	owner.fill(-1)
	for j in dets.size():
		var d: Dictionary = dets[j]
		for i in tracks.size():
			var tr: Track = tracks[i]
			if not tr.confirmed or tr.cls != d.cls or tr.extent < 1.5:
				continue
			var reach := tr.extent / 2.0 + 0.8
			if Vector2(d.pos.x - tr.x[0], d.pos.z - tr.x[1]).length() <= reach:
				owner[j] = i if owner[j] == -1 else -2 # -2: ambiguous, leave it alone
	var groups := {}
	var out := []
	for j in dets.size():
		if owner[j] >= 0:
			groups.get_or_add(owner[j], []).append(dets[j])
		else:
			out.append(dets[j])
	for i in groups:
		var parts: Array = groups[i]
		out.append(parts[0] if parts.size() == 1 else clustering.merged(parts, sensor))
	return out


## Two tracks of one class that sit on top of each other and move alike are
## the same object (a fragment that got its own track): keep the older.
func _merge_duplicates() -> void:
	var drop := {}
	for i in tracks.size():
		var a: Track = tracks[i]
		if a in drop:
			continue
		for j in range(i + 1, tracks.size()):
			var b: Track = tracks[j]
			if b in drop or b.cls != a.cls:
				continue
			var lim := 1.2 if a.cls != "vehicle" else 2.0
			if a.pos().distance_to(b.pos()) < lim and a.vel().distance_to(b.vel()) < 2.0:
				drop[b if b.hits <= a.hits else a] = true
	if not drop.is_empty():
		tracks = tracks.filter(func(t): return not t in drop)


## Confirmed tracks in the Perception.objects format.
func objects(y := 0.0) -> Dictionary:
	var out := {}
	for tr in tracks:
		if not tr.confirmed:
			continue
		var p: Vector2 = tr.pos()
		var v: Vector2 = tr.vel()
		var heading: float = tr.x[3] if tr.model == "ctrv" else (atan2(v.y, v.x) if v.length() > 0.5 else tr.box_heading)
		out[tr.id] = {id = tr.id, cls = tr.cls, pos = Vector3(p.x, y, p.y), vel = Vector3(v.x, 0.0, v.y),
				points = tr.points, last_seen = tr.last_seen, age = tr.age, cov = tr.pos_cov(),
				heading = heading, yaw_rate = tr.x[4] if tr.model == "ctrv" else 0.0,
				length = tr.length, width = tr.width, model = tr.model, still_time = tr.still}
	return out


## Measurement noise (1 sigma, m) of a detection's position.
static func _r(d: Dictionary) -> float:
	var e: float = d.get("extent", 0.0)
	var k := 0.15 if d.cls == "vehicle" and d.get("length", 0.0) > 0.0 else 0.3
	return maxf(R_POS.get(d.cls, 0.3), k * e)


func _associate(dets: Array) -> PackedInt32Array:
	var cost := []
	for tr in tracks:
		var row := PackedFloat64Array()
		row.resize(dets.size())
		var p00: float = tr.P[0][0]
		var p01: float = tr.P[0][1]
		var p10: float = tr.P[1][0]
		var p11: float = tr.P[1][1]
		var tx: float = tr.x[0]
		var tz: float = tr.x[1]
		for j in dets.size():
			var d: Dictionary = dets[j]
			row[j] = 1e9
			if d.cls != tr.cls:
				continue
			var y := Vector2(d.pos.x - tx, d.pos.z - tz)
			if y.length() > maxf(MAX_JUMP, d.get("extent", 0.0)):
				continue
			# Innovation covariance S = P_pos + r^2 I, inverted in closed form.
			var r := _r(d)
			var a := p00 + r * r
			var b := p01
			var c := p10
			var e := p11 + r * r
			var det := a * e - b * c
			if absf(det) < 1e-12:
				continue
			var m2: float = (y.x * (e * y.x - b * y.y) + y.y * (-c * y.x + a * y.y)) / det
			if m2 <= GATE:
				row[j] = m2
		cost.append(row)
	return Hungarian.solve(cost, 1e9)


func _new_track(d: Dictionary, now: float) -> Track:
	var tr := Track.new()
	tr.id = _next_id
	_next_id += 1
	tr.cls = d.cls
	tr.x = PackedFloat64Array([d.pos.x, d.pos.z, 0.0, 0.0])
	var r := _r(d)
	# Speed unknown: up to ~motorway speed for cars, a run for pedestrians.
	var sv := 15.0 if d.cls == "vehicle" else (3.0 if d.cls == "pedestrian" else 1.0)
	tr.P = Mat.diag([r * r, r * r, sv * sv, sv * sv])
	tr.hits = 1
	tr.points = d.points
	tr.last_seen = now
	tr.length = d.length
	tr.width = d.width
	tr.box_heading = d.heading
	tr.extent = maxf(d.get("extent", 0.0), d.length)
	return tr


# --- prediction -------------------------------------------------------------------

func _predict(tr: Track, dt: float) -> void:
	if dt <= 0.0:
		return
	if tr.model == "ctrv":
		_predict_ctrv(tr, dt)
		return
	# Constant velocity: x' = F x, P' = F P F^T + Q with F = [[I, dt I], [0, I]],
	# written out (F is sparse) instead of general matrix products.
	tr.x[0] += dt * tr.x[2]
	tr.x[1] += dt * tr.x[3]
	var q: float = pow(Q_ACCEL.get(tr.cls, 2.0), 2)
	var dt2 := dt * dt
	var dt3 := dt2 * dt / 2.0 * q
	var dt4 := dt2 * dt2 / 4.0 * q
	var P: Array = tr.P
	# FP: rows 0, 1 gain dt * rows 2, 3.
	var fp := []
	for i in 4:
		var row := PackedFloat64Array(P[i])
		if i < 2:
			var lo: PackedFloat64Array = P[i + 2]
			for j in 4:
				row[j] += dt * lo[j]
		fp.append(row)
	var out := []
	for i in 4:
		var r: PackedFloat64Array = fp[i]
		var row := PackedFloat64Array([r[0] + dt * r[2], r[1] + dt * r[3], r[2], r[3]])
		out.append(row)
	out[0][0] += dt4
	out[1][1] += dt4
	out[0][2] += dt3
	out[2][0] += dt3
	out[1][3] += dt3
	out[3][1] += dt3
	out[2][2] += dt2 * q
	out[3][3] += dt2 * q
	for i in 4:
		for j in range(i + 1, 4):
			var m: float = (out[i][j] + out[j][i]) / 2.0
			out[i][j] = m
			out[j][i] = m
	tr.P = out


## CTRV process model for one (augmented) sigma point.
static func ctrv(s: PackedFloat64Array, dt: float) -> PackedFloat64Array:
	var px := s[0]
	var pz := s[1]
	var v := s[2]
	var psi := s[3]
	var w := s[4]
	var na := s[5] if s.size() > 5 else 0.0
	var nw := s[6] if s.size() > 6 else 0.0
	if absf(w) > 1e-3:
		px += v / w * (sin(psi + w * dt) - sin(psi))
		pz += v / w * (-cos(psi + w * dt) + cos(psi))
	else:
		px += v * cos(psi) * dt
		pz += v * sin(psi) * dt
	px += 0.5 * dt * dt * cos(psi) * na
	pz += 0.5 * dt * dt * sin(psi) * na
	return PackedFloat64Array([px, pz, v + dt * na, psi + w * dt + 0.5 * dt * dt * nw, w + dt * nw])


func _predict_ctrv(tr: Track, dt: float) -> void:
	const n := 5
	const na := 7
	var lam := 3.0 - na
	var k := sqrt(lam + na)
	# The augmented covariance is block diagonal (state, then the two process
	# noises), so its Cholesky factor is chol(P) next to sqrt(noise).
	var L := PackedFloat64Array()
	L.resize(n * n)
	var P: Array = tr.P
	for j in n:
		var sum: float = P[j][j]
		for c in j:
			sum -= L[j * n + c] * L[j * n + c]
		var d := sqrt(maxf(sum, 1e-12))
		L[j * n + j] = d
		for i in range(j + 1, n):
			var s2: float = P[i][j]
			for c in j:
				s2 -= L[i * n + c] * L[j * n + c]
			L[i * n + j] = s2 / d
	# Sigma points through the CTRV model, stored flat: 15 points x 5.
	var sig := PackedFloat64Array()
	sig.resize((2 * na + 1) * n)
	var base := tr.x
	var pt := PackedFloat64Array()
	pt.resize(na)
	for sidx in 2 * na + 1:
		for r in n:
			pt[r] = base[r]
		pt[5] = 0.0
		pt[6] = 0.0
		if sidx > 0:
			var col := (sidx - 1) / 2
			var sgn := k if (sidx - 1) % 2 == 0 else -k
			if col < n:
				for r in n:
					pt[r] += sgn * L[r * n + col]
			elif col == 5:
				pt[5] = sgn * CTRV_Q_ACCEL
			else:
				pt[6] = sgn * CTRV_Q_YAWACC
		var px := pt[0]
		var pz := pt[1]
		var v := pt[2]
		var psi := pt[3]
		var w := pt[4]
		var nacc := pt[5]
		var nw := pt[6]
		if absf(w) > 1e-3:
			px += v / w * (sin(psi + w * dt) - sin(psi))
			pz += v / w * (-cos(psi + w * dt) + cos(psi))
		else:
			px += v * cos(psi) * dt
			pz += v * sin(psi) * dt
		px += 0.5 * dt * dt * cos(psi) * nacc
		pz += 0.5 * dt * dt * sin(psi) * nacc
		var o := sidx * n
		sig[o] = px
		sig[o + 1] = pz
		sig[o + 2] = v + dt * nacc
		sig[o + 3] = psi + w * dt + 0.5 * dt * dt * nw
		sig[o + 4] = w + dt * nw
	var w0 := lam / (lam + na)
	var wi := 0.5 / (lam + na)
	# Mean, with the heading averaged as residuals from the centre point.
	var x := PackedFloat64Array()
	x.resize(n)
	var ref: float = sig[3]
	var dpsi := 0.0
	for sidx in 2 * na + 1:
		var w := w0 if sidx == 0 else wi
		var o := sidx * n
		x[0] += w * sig[o]
		x[1] += w * sig[o + 1]
		x[2] += w * sig[o + 2]
		x[4] += w * sig[o + 4]
		dpsi += w * wrapf(sig[o + 3] - ref, -PI, PI)
	x[3] = wrapf(ref + dpsi, -PI, PI)
	var C := PackedFloat64Array()
	C.resize(n * n)
	var d := PackedFloat64Array()
	d.resize(n)
	for sidx in 2 * na + 1:
		var w := w0 if sidx == 0 else wi
		var o := sidx * n
		for r in n:
			d[r] = sig[o + r] - x[r]
		d[3] = wrapf(d[3], -PI, PI)
		for r in n:
			var wr := w * d[r]
			for c in range(r, n):
				C[r * n + c] += wr * d[c]
	var out := []
	for r in n:
		var row := PackedFloat64Array()
		row.resize(n)
		for c in n:
			row[c] = C[r * n + c] if c >= r else C[c * n + r]
		# A small floor keeps P positive definite despite the negative centre weight.
		row[r] += 1e-6
		out.append(row)
	tr.x = x
	tr.P = out


# --- update ---------------------------------------------------------------------

func _update(tr: Track, d: Dictionary, now: float) -> void:
	var r := _r(d)
	_update_linear(tr, [0, 1], PackedFloat64Array([d.pos.x - tr.x[0], d.pos.z - tr.x[1]]), Mat.eye(2, r * r))
	if tr.model == "ctrv" and not is_nan(d.heading) and d.points.size() >= 6:
		# The box only knows its axis: compare mod PI.
		var y := wrapf(d.heading - tr.x[3], -PI / 2.0, PI / 2.0)
		_update_linear(tr, [3], PackedFloat64Array([y]), [PackedFloat64Array([R_HEADING * R_HEADING])])
		tr.x[3] = wrapf(tr.x[3], -PI, PI)
	tr.hits += 1
	tr.unseen = 0.0
	tr.last_seen = now
	tr.points = d.points
	tr.extent = maxf(tr.extent * 0.995, maxf(d.get("extent", 0.0), d.length))
	if d.length > 0.0:
		tr.length = d.length
		tr.width = d.width
		tr.box_heading = d.heading
	if not tr.confirmed and tr.hits >= CONFIRM_HITS:
		tr.confirmed = true
	if tr.cls == "vehicle" and tr.model == "cv" and tr.age >= CTRV_AGE and tr.vel().length() > CTRV_SPEED:
		_to_ctrv(tr)


## Kalman update for a measurement of the state components `idx` (H picks
## them out), with residual `y` and noise covariance `R`.
func _update_linear(tr: Track, idx: Array, y: PackedFloat64Array, R: Array) -> void:
	var n := tr.x.size()
	var m := idx.size()
	var PHt := Mat.zeros(n, m) # P H^T
	for i in n:
		for j in m:
			PHt[i][j] = tr.P[i][idx[j]]
	var S := Mat.zeros(m, m)
	for i in m:
		for j in m:
			S[i][j] = tr.P[idx[i]][idx[j]] + R[i][j]
	var K := Mat.mul(PHt, Mat.inv(S))
	var dx := Mat.mul_vec(K, y)
	for i in n:
		tr.x[i] += dx[i]
	# P = P - K H P, with H P the rows `idx` of P.
	var HP := []
	for j in m:
		HP.append(PackedFloat64Array(tr.P[idx[j]]))
	tr.P = Mat.sym(Mat.add(tr.P, Mat.mul(K, HP), -1.0))


## Switch a CV vehicle track to CTRV, carrying over speed, heading and
## their uncertainty.
func _to_ctrv(tr: Track) -> void:
	var v: Vector2 = tr.vel()
	var speed := v.length()
	var psi := atan2(v.y, v.x)
	var var_v: float = (tr.P[2][2] + tr.P[3][3]) / 2.0
	var x := PackedFloat64Array([tr.x[0], tr.x[1], speed, psi, 0.0])
	var P := Mat.zeros(5, 5)
	P[0][0] = tr.P[0][0]
	P[0][1] = tr.P[0][1]
	P[1][0] = tr.P[1][0]
	P[1][1] = tr.P[1][1]
	P[2][2] = var_v
	P[3][3] = clampf(var_v / (speed * speed), 0.01, 1.0)
	P[4][4] = 0.25
	tr.x = x
	tr.P = P
	tr.model = "ctrv"
