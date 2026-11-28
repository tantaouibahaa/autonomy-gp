extends TestCase

## Every project script must compile: a parse error in a script only the
## simulator loads would otherwise hang a batch run instead of failing it.

const DIRS := ["res://autonomy", "res://traffic", "res://pedestrians", "res://props", "res://tests"]


func test_all_scripts_compile() -> void:
	var files := []
	for d in DIRS:
		_collect(d, files)
	check(files.size() > 20, "found the project scripts (%d)" % files.size())
	for f in files:
		var s := load(f) as GDScript
		check(s != null and s.can_instantiate(), "%s does not compile" % f)
	for f in ["res://npc_car.gd", "res://traffic_seeder.gd", "res://player_car.gd"]:
		var s := load(f) as GDScript
		check(s != null and s.can_instantiate(), "%s does not compile" % f)


func _collect(dir: String, out: Array) -> void:
	for f in DirAccess.get_files_at(dir):
		if f.ends_with(".gd"):
			out.append(dir.path_join(f))
	for sub in DirAccess.get_directories_at(dir):
		_collect(dir.path_join(sub), out)
