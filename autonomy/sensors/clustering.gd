class_name Clustering
extends RefCounted

## Point cloud -> detections. Returns are grouped by Euclidean clustering on
## the ground plane (a grid hash), separately per segmentation label, so a
## pedestrian next to a car stays a pedestrian. The neighbour distance grows
## with range: neighbouring beams hit a car `range * angular resolution`
## apart, 1.6 m at 25 m for the roof lidar, so a fixed radius would break
## every distant car into fragments.
## Vehicle clusters get an oriented box from L-shape fitting (Zhang et al.
## 2017, closeness criterion), extended to a typical car size on the side the
## sensor can't see: a lidar only ever sees the near faces, and their centroid
## would sit a metre or two off the car's real centre.

const CAR_LENGTH := 4.4
const CAR_WIDTH := 1.9

## Max gap between returns of one object near the sensor, m...
var eps := 1.1
## ...growing with range by this many radians (a bit over the coarsest
## lidar's beam spacing in one scan).
var eps_per_m := 0.075
## Never more than this: two cars a lane apart must stay two cars.
var eps_max := 2.6
## Fewest returns that make a detection.
var min_points := 1


## `points`: Array of {point: Vector3, cls: String}. `sensor`: where the
## returns were seen from. Returns Array of detections
## {cls, pos: Vector3, points: Array[Vector3], heading: float (rad, NAN if
## unknown), length, width}.
func detect(points: Array, sensor: Vector3) -> Array:
	var by_cls := {}
	for p in points:
		if p.cls == "building":
			continue
		by_cls.get_or_add(p.cls, []).append(p.point)
	var out := []
	for cls in by_cls:
		for cluster in _clusters(by_cls[cls], sensor):
			if cluster.size() < min_points:
				continue
			out.append(_detection(cls, cluster, sensor))
	return out


func _clusters(pts: Array, sensor: Vector3) -> Array:
	var cell := eps_max
	var grid := {}
	for i in pts.size():
		var p: Vector3 = pts[i]
		grid.get_or_add(Vector2i(floori(p.x / cell), floori(p.z / cell)), []).append(i)
	var label := PackedInt32Array()
	label.resize(pts.size())
	label.fill(-1)
	var clusters := []
	var radius := PackedFloat32Array()
	radius.resize(pts.size())
	for i in pts.size():
		var q: Vector3 = pts[i]
		var r := Vector2(q.x - sensor.x, q.z - sensor.z).length()
		radius[i] = clampf(r * eps_per_m, eps, eps_max)
	for i in pts.size():
		if label[i] >= 0:
			continue
		var members := [i]
		label[i] = clusters.size()
		var k := 0
		while k < members.size():
			var p: Vector3 = pts[members[k]]
			var rp := radius[members[k]]
			var c := Vector2i(floori(p.x / cell), floori(p.z / cell))
			for dx in [-1, 0, 1]:
				for dz in [-1, 0, 1]:
					for j in grid.get(c + Vector2i(dx, dz), []):
						if label[j] >= 0:
							continue
						var q: Vector3 = pts[j]
						var e := maxf(rp, radius[j])
						if (q.x - p.x) * (q.x - p.x) + (q.z - p.z) * (q.z - p.z) <= e * e:
							label[j] = clusters.size()
							members.append(j)
			k += 1
		var cl := []
		for m in members:
			cl.append(pts[m])
		clusters.append(cl)
	return clusters


## One detection from the points of several (fragments of one object).
func merged(parts: Array, sensor: Vector3) -> Dictionary:
	var pts := []
	for d in parts:
		pts.append_array(d.points)
	return _detection(parts[0].cls, pts, sensor)


func _detection(cls: String, pts: Array, sensor: Vector3) -> Dictionary:
	var c := Vector3.ZERO
	for p in pts:
		c += p
	c /= pts.size()
	var lo := Vector2(INF, INF)
	var hi := Vector2(-INF, -INF)
	for p in pts:
		lo = Vector2(minf(lo.x, p.x), minf(lo.y, p.z))
		hi = Vector2(maxf(hi.x, p.x), maxf(hi.y, p.z))
	var d := {cls = cls, pos = c, points = pts, heading = NAN, length = 0.0, width = 0.0,
			extent = (hi - lo).length()}
	if cls == "vehicle" and pts.size() >= 3:
		var box := fit_box(pts, sensor, CAR_LENGTH, CAR_WIDTH)
		d.pos = Vector3(box.center.x, c.y, box.center.y)
		d.heading = box.heading
		d.length = box.length
		d.width = box.width
	return d


## L-shape fit: {center: Vector2 (x, z), heading (rad, along the long side,
## mod PI), length, width}, extended to at least `length` x `width` away from
## `sensor`.
static func fit_box(pts: Array, sensor: Vector3, length: float, width: float) -> Dictionary:
	var best_theta := 0.0
	var best_score := -INF
	var theta := 0.0
	while theta < PI / 2.0:
		var e1 := Vector2(cos(theta), sin(theta))
		var e2 := Vector2(-sin(theta), cos(theta))
		var c1 := PackedFloat64Array()
		var c2 := PackedFloat64Array()
		for p in pts:
			var q := Vector2(p.x, p.z)
			c1.append(q.dot(e1))
			c2.append(q.dot(e2))
		var lo1 := INF
		var hi1 := -INF
		var lo2 := INF
		var hi2 := -INF
		for i in c1.size():
			lo1 = minf(lo1, c1[i])
			hi1 = maxf(hi1, c1[i])
			lo2 = minf(lo2, c2[i])
			hi2 = maxf(hi2, c2[i])
		var score := 0.0
		for i in c1.size():
			var d1 := minf(hi1 - c1[i], c1[i] - lo1)
			var d2 := minf(hi2 - c2[i], c2[i] - lo2)
			score += 1.0 / maxf(minf(d1, d2), 0.05)
		if score > best_score:
			best_score = score
			best_theta = theta
		theta += deg_to_rad(3.0)
	var e1 := Vector2(cos(best_theta), sin(best_theta))
	var e2 := Vector2(-sin(best_theta), cos(best_theta))
	var lo := Vector2(INF, INF)
	var hi := Vector2(-INF, -INF)
	for p in pts:
		var q := Vector2(p.x, p.z)
		var u := Vector2(q.dot(e1), q.dot(e2))
		lo = Vector2(minf(lo.x, u.x), minf(lo.y, u.y))
		hi = Vector2(maxf(hi.x, u.x), maxf(hi.y, u.y))
	var ext := hi - lo
	# The longer visible side is the car's length, unless both are short.
	var long_axis := 0 if ext.x >= ext.y else 1
	var size := Vector2(length, width) if long_axis == 0 else Vector2(width, length)
	var s := Vector2(sensor.x, sensor.z)
	var su := Vector2(s.dot(e1), s.dot(e2))
	# Grow each axis away from the sensor up to the model size.
	for ax in 2:
		if hi[ax] - lo[ax] < size[ax]:
			if su[ax] <= (lo[ax] + hi[ax]) / 2.0:
				hi[ax] = lo[ax] + size[ax]
			else:
				lo[ax] = hi[ax] - size[ax]
	var mid := (lo + hi) / 2.0
	var center := e1 * mid.x + e2 * mid.y
	var heading := best_theta if long_axis == 0 else best_theta + PI / 2.0
	return {center = center, heading = fposmod(heading, PI), length = maxf(hi[long_axis] - lo[long_axis], 0.0),
			width = maxf(hi[1 - long_axis] - lo[1 - long_axis], 0.0)}
