class_name TestCase
extends RefCounted

## Base class for the unit tests in tests/. Every method whose name starts
## with "test_" is a test; it may `await`. Record failures with the checks.

var tree: SceneTree
var failures: PackedStringArray = []


func check(cond: bool, what: String) -> void:
	if not cond:
		failures.append(what)


func near(a: float, b: float, what: String, eps := 1e-3) -> void:
	if absf(a - b) > eps:
		failures.append("%s: expected %.5f, got %.5f" % [what, b, a])


## Load the city once per test file and wait for its lane graph.
func city() -> Node3D:
	var root := tree.root
	var c := root.get_node_or_null("TestCity") as Node3D
	if c:
		return c
	c = (load("res://node_3d.tscn") as PackedScene).instantiate()
	c.name = "TestCity"
	root.add_child(c)
	var net := c.get_node("TrafficNetwork") as TrafficNetwork
	if not net.is_built:
		await net.built
	return c
