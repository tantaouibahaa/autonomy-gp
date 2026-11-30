class_name Batcher
extends RefCounted

## Merges the city's repeated static meshes (crosswalk stripes, street
## lights, trees, buildings, signal poles) into MultiMeshes at load time: one
## draw call per mesh and map chunk instead of one per object.
##
## Only things that never move or change material are merged: nothing under
## the traffic, nothing skinned, nothing flagged with the "dynamic" meta.
## Rendering only: collision bodies stay where they are, so physics, sensors
## and seeded runs are unchanged.

## Map chunk edge (m): coarse enough to batch well, fine enough to cull.
const CHUNK := 160.0
## A mesh needs this many copies to be worth a MultiMesh.
const MIN_COPIES := 3
## Flat things (road paint) don't need to cast shadows.
const FLAT := 0.08


## Batch everything eligible under `root`, skipping `skip` subtrees.
## Returns the number of mesh instances merged.
static func run(root: Node3D, skip: Array = []) -> int:
	var groups := {}
	for mi: MeshInstance3D in root.find_children("*", "MeshInstance3D", true, false):
		if not _eligible(mi, root, skip):
			continue
		var key := _key(mi)
		if key == "":
			continue
		groups.get_or_add(key, []).append(mi)
	var merged := 0
	for key in groups:
		var list: Array = groups[key]
		if list.size() < MIN_COPIES:
			continue
		var chunks := {}
		for mi: MeshInstance3D in list:
			var p := mi.global_position
			chunks.get_or_add(Vector2i(floori(p.x / CHUNK), floori(p.z / CHUNK)), []).append(mi)
		for c in chunks:
			_build(root, chunks[c])
		for mi: MeshInstance3D in list:
			mi.visible = false
		merged += list.size()
	return merged


static func _eligible(mi: MeshInstance3D, root: Node, skip: Array) -> bool:
	if not mi.is_visible_in_tree() or mi.mesh == null or mi.mesh is ImmediateMesh:
		return false
	if mi.has_meta("dynamic") or mi.skeleton != NodePath("") and mi.get_node_or_null(mi.skeleton) is Skeleton3D:
		return false
	if mi.get_surface_override_material_count() > 0:
		for i in mi.get_surface_override_material_count():
			if mi.get_surface_override_material(i) != null:
				return false
	var n: Node = mi
	while n and n != root:
		if n in skip or n.is_in_group("cars") or n.is_in_group("pedestrians") or n.has_meta("dynamic"):
			return false
		n = n.get_parent()
	return true


static func _key(mi: MeshInstance3D) -> String:
	var m := mi.mesh
	var mesh_key := str(m.get_instance_id())
	if m is BoxMesh:
		mesh_key = "box%s:%d" % [(m as BoxMesh).size, _id((m as BoxMesh).material)]
	elif m is CylinderMesh:
		var c := m as CylinderMesh
		mesh_key = "cyl%f:%f:%f:%d" % [c.top_radius, c.bottom_radius, c.height, _id(c.material)]
	elif m is SphereMesh:
		var s := m as SphereMesh
		mesh_key = "sph%f:%f:%d" % [s.radius, s.height, _id(s.material)]
	return "%s|%d|%d|%d|%f" % [mesh_key, _id(mi.material_override), mi.cast_shadow, mi.layers, mi.visibility_range_end]


static func _id(o: Object) -> int:
	return o.get_instance_id() if o else 0


static func _build(root: Node3D, list: Array) -> void:
	var first: MeshInstance3D = list[0]
	var mm := MultiMesh.new()
	mm.transform_format = MultiMesh.TRANSFORM_3D
	mm.mesh = first.mesh
	mm.instance_count = list.size()
	var inv := root.global_transform.affine_inverse()
	for i in list.size():
		mm.set_instance_transform(i, inv * (list[i] as MeshInstance3D).global_transform)
	var mmi := MultiMeshInstance3D.new()
	mmi.name = "Batch_%s" % first.name
	mmi.multimesh = mm
	mmi.material_override = first.material_override
	mmi.layers = first.layers
	var height := first.mesh.get_aabb().size.y * first.global_transform.basis.get_scale().y
	mmi.cast_shadow = GeometryInstance3D.SHADOW_CASTING_SETTING_OFF if height < FLAT else first.cast_shadow
	root.add_child(mmi)
