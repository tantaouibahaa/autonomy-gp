extends SceneTree

## Minimal test runner, no addon needed:
##   godot --headless --path . --script res://tests/run_tests.gd [-- filter]
## Runs every test_* method of every tests/test_*.gd file, prints a report and
## exits with 1 if anything failed.


func _initialize() -> void:
	_run.call_deferred()


func _run() -> void:
	var filter := ""
	var args := OS.get_cmdline_user_args()
	if not args.is_empty():
		filter = args[0]
	var files := Array(DirAccess.get_files_at("res://tests")).filter(
			func(f): return f.begins_with("test_") and f.ends_with(".gd") and f != "test_case.gd")
	files.sort()
	var passed := 0
	var failed := 0
	for f in files:
		var script: GDScript = load("res://tests/" + f)
		for m in script.get_script_method_list():
			var name: String = m.name
			if not name.begins_with("test_") or (filter != "" and not filter in f + ":" + name):
				continue
			var t: TestCase = script.new()
			t.tree = self
			var started := Time.get_ticks_msec()
			await t.call(name)
			var ms := Time.get_ticks_msec() - started
			if t.failures.is_empty():
				passed += 1
				print("  ok    %s:%s  (%d ms)" % [f.get_basename(), name, ms])
			else:
				failed += 1
				print("  FAIL  %s:%s" % [f.get_basename(), name])
				for x in t.failures:
					print("        - ", x)
		var c := root.get_node_or_null("TestCity")
		if c:
			c.queue_free()
			await process_frame
	print("%d passed, %d failed" % [passed, failed])
	quit(1 if failed > 0 else 0)
