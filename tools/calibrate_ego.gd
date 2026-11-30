extends SceneTree

## Measures the ego car's response on a flat plane, headless:
##   godot --headless --path . --script res://tools/calibrate_ego.gd
## Prints acceleration per unit of engine force, deceleration per unit of
## brake at several brake levels, and peak lateral acceleration on a circle
## (what ego_car.gd needs to turn m/s^2 into actuator commands).

var car: VehicleBody3D
var step := 0
var t := 0.0
var v0 := 0.0
var lat_peak := 0.0
const BRAKES := [5.0, 10.0, 20.0, 40.0]


func _initialize() -> void:
	var ground := StaticBody3D.new()
	var cs := CollisionShape3D.new()
	var box := BoxShape3D.new()
	box.size = Vector3(6000, 1, 6000)
	cs.shape = box
	ground.add_child(cs)
	ground.position = Vector3(0, -0.5, 0)
	root.add_child(ground)
	car = load("res://autonomy/ego/ego_car.tscn").instantiate()
	car.set_script(null) # actuators only: no autopilot, no sensors
	for n in ["Autopilot", "Perception", "FrontLidar", "SurroundLidar", "LightCamera"]:
		var c := car.get_node_or_null(n)
		if c:
			c.free()
	root.add_child(car)
	car.position = Vector3(0, 0.4, 0)


func _physics_process(delta: float) -> bool:
	t += delta
	var v: float = car.linear_velocity.dot(car.global_basis.z)
	# 0: settle, 1: engine test, 2+2k: get to 20 m/s, 3+2k: brake BRAKES[k], 10: circle
	if step == 0:
		if t > 1.5:
			step = 1
			t = 0.0
			v0 = v
	elif step == 1:
		car.engine_force = 1000.0
		if t > 2.0:
			print("engine: %.5f m/s^2 per unit engine force (2 driven wheels, mass %.0f)" % [(v - v0) / t / 1000.0, car.mass])
			step = 2
			t = 0.0
	elif step < 10 and step % 2 == 0:
		car.brake = 0.0
		car.engine_force = 4000.0
		if v > 20.0:
			car.engine_force = 0.0
			step += 1
			t = 0.0
			v0 = v
	elif step < 10:
		var b: float = BRAKES[(step - 3) / 2]
		car.brake = b
		if t > 0.8:
			print("brake %4.0f: %.2f m/s^2  (%.3f per unit)" % [b, (v0 - v) / t, (v0 - v) / t / b])
			step += 1
			t = 0.0
			if step == 11:
				step = 10
	elif step == 10:
		car.brake = 0.0
		car.steering = 0.3
		car.engine_force = 700.0 + 60.0 * t
		lat_peak = maxf(lat_peak, absf(car.angular_velocity.y * v))
		if t > 25.0:
			print("circle: peak lateral %.2f m/s^2, final v %.1f m/s" % [lat_peak, v])
			quit()
	if t > 60.0:
		print("timeout at step ", step, " v ", v)
		quit()
	return false
