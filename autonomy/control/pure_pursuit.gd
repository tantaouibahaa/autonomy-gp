class_name PurePursuit
extends RefCounted

## Pure-pursuit steering: aim the rear axle at a point `lookahead` meters
## down the reference path and steer onto the circular arc that reaches it.
##   delta = atan(2 L sin(alpha) / Ld)

var wheelbase := 1.98
var gain := 0.45 # lookahead seconds
var min_lookahead := 3.5
var max_lookahead := 18.0

## Last target point, for debug drawing.
var target := Vector3.ZERO


func lookahead(speed: float) -> float:
	return clampf(min_lookahead + gain * speed, min_lookahead, max_lookahead)


## Steering angle in radians, positive = left.
func steer(rear_axle: Vector3, heading: Vector3, speed: float, path: RefPath, s_car: float) -> float:
	var ld := lookahead(absf(speed))
	var h := Vector3(heading.x, 0.0, heading.z).normalized()
	target = path.point_at(s_car + ld)
	var to := target - rear_axle
	to.y = 0.0
	var alpha := atan2(h.cross(to).y, h.dot(to))
	# Far off the path or turned across it, the usual target can sit beside
	# or behind the car, inside its turning circle: chasing it means circling.
	# Look further along for a point ahead of us instead.
	var extra := 2.0
	while absf(alpha) > deg_to_rad(70.0) and extra < 40.0:
		var t := path.point_at(s_car + ld + extra)
		var to2 := t - rear_axle
		to2.y = 0.0
		var a2 := atan2(h.cross(to2).y, h.dot(to2))
		if absf(a2) < absf(alpha):
			target = t
			to = to2
			alpha = a2
		extra += 2.0
	if to.length() < 0.5:
		return 0.0
	return atan2(2.0 * wheelbase * sin(alpha), to.length())
