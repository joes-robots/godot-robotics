extends "res://tests/test_base.gd"
## MujocoGeom's mesh shape: any Godot Mesh becomes a MuJoCo mesh asset, which
## gives the geom its mass and its collision shape.

var MESH: int = ClassDB.class_get_integer_constant("MujocoGeom", "SHAPE_MESH")
var FREE: int = ClassDB.class_get_integer_constant("MujocoJoint", "TYPE_FREE")
const EXACT := 1
const LEGACY := 2
const SHELL := 3

var compiles := 0


func new_node(type: String, parent: Node, node_name: String) -> Node3D:
	return add(parent, ClassDB.instantiate(type), node_name)


## A world without gravity holding one free body.
func new_world(world_name: String) -> Array:
	var world := new_node("MujocoWorld", root, world_name)
	world.paused = true
	world.set("option_gravity", Vector3.ZERO)
	world.connect("compiled", func(): compiles += 1)
	var body := new_node("MujocoBody", world, "Body")
	new_node("MujocoJoint", body, "Free").type = FREE
	return [world, body]


func new_mesh_geom(parent: Node, geom_name: String, mesh: Mesh) -> Node3D:
	var geom := new_node("MujocoGeom", parent, geom_name)
	geom.shape = MESH
	geom.mesh = mesh
	return geom


func box_mesh(size: Vector3) -> BoxMesh:
	var mesh := BoxMesh.new()
	mesh.size = size
	return mesh


## The body's mass, from how fast it speeds up under 1 N for a second.
func mass_of(world: Node3D, body: Node3D) -> float:
	world.compile()
	body.applied_force = Vector3(1, 0, 0)
	world.step(500)
	var speed: float = body.get_linear_velocity().x
	body.applied_force = Vector3.ZERO
	return 1.0 / speed if speed > 0 else INF


## How many <mesh> assets the compiled model has.
func mesh_assets(world: Node3D) -> int:
	return world.to_mjcf().count("<mesh ")


func run() -> void:
	test_fields()
	test_mass_from_volume()
	test_winding()
	test_sharing()
	await test_editing_the_mesh()
	test_without_a_mesh()
	test_drawing_and_saving()


func test_fields() -> void:
	var geom: Node3D = ClassDB.instantiate("MujocoGeom")
	geom.shape = MESH
	check("the mesh shape has no size fields", geom.get_property_list().filter(
			func(p): return p.name in ["radius", "half_extents", "radii"] and p.usage & PROPERTY_USAGE_EDITOR).is_empty())
	check("and shows mesh, mesh_inertia and max_hull_vertices", geom.get_property_list().filter(
			func(p): return p.name in ["mesh", "mesh_inertia", "max_hull_vertices"] and p.usage & PROPERTY_USAGE_EDITOR).size() == 3)
	check("no mesh until one is given", geom.mesh == null)
	check("MuJoCo's default mesh inertia (legacy)", geom.mesh_inertia == LEGACY)
	check("no limit on hull vertices by default", geom.max_hull_vertices == -1)
	geom.shape = ClassDB.class_get_integer_constant("MujocoGeom", "SHAPE_SPHERE")
	check("the mesh fields are hidden for other shapes", geom.get_property_list().filter(
			func(p): return p.name == "mesh" and p.usage & PROPERTY_USAGE_EDITOR).is_empty())
	geom.free()


func test_mass_from_volume() -> void:
	var parts := new_world("Volume")
	var world: Node3D = parts[0]
	var body: Node3D = parts[1]
	# A 1 x 2 x 3 m box at density 1: 6 kg. (Named, so the test can tell the
	# asset from the geom: unnamed, the asset would take the geom's name.)
	var mesh := box_mesh(Vector3(1, 2, 3))
	mesh.resource_name = "box"
	var geom := new_mesh_geom(body, "Box", mesh)
	geom.density = 1.0
	check_near("mass from the mesh's volume", mass_of(world, body), 6.0, 1e-3)

	var attributes: Dictionary = mjcf_elements(world.to_mjcf()).get("Body/Box", {})
	check("the geom is a mesh geom", attributes.get("type", "") == "mesh")
	var asset: Dictionary = mjcf_elements(world.to_mjcf()).get(attributes.get("mesh", ""), {})
	# BoxMesh keeps 24 vertices (4 per face); each corner position goes to MuJoCo once.
	check("the asset is named after the mesh", attributes.get("mesh", "") == "box")
	check("the asset has the box's 8 corners", asset.get("vertex", "").split_floats(" ").size() == 8 * 3)

	geom.mesh_inertia = EXACT
	check_near("the same with exact inertia", mass_of(world, body), 6.0, 1e-3)
	# A shell's mass is spread over its surface: 2 (1*2 + 2*3 + 1*3) = 22 m^2.
	geom.mesh_inertia = SHELL
	check_near("over the surface with shell inertia", mass_of(world, body), 22.0, 1e-2)
	world.free()


func test_winding() -> void:
	# A tetrahedron on three axes, triangles clockwise seen from outside, as
	# Godot has them. Exact inertia uses the triangles themselves, so it only
	# finds the right volume (1/6) if they reach MuJoCo the right way round.
	var o := Vector3.ZERO
	var x := Vector3(1, 0, 0)
	var y := Vector3(0, 1, 0)
	var z := Vector3(0, 0, 1)
	var arrays := []
	arrays.resize(Mesh.ARRAY_MAX)
	arrays[Mesh.ARRAY_VERTEX] = PackedVector3Array([o, x, y, o, z, x, o, y, z, x, z, y])
	var mesh := ArrayMesh.new()
	mesh.add_surface_from_arrays(Mesh.PRIMITIVE_TRIANGLES, arrays)

	var parts := new_world("Winding")
	var world: Node3D = parts[0]
	var body: Node3D = parts[1]
	var geom := new_mesh_geom(body, "Tetrahedron", mesh)
	geom.mesh_inertia = EXACT
	geom.density = 6.0
	check_near("a hand-made mesh has the right volume", mass_of(world, body), 1.0, 1e-3)
	world.free()


func test_sharing() -> void:
	var parts := new_world("Sharing")
	var world: Node3D = parts[0]
	var body: Node3D = parts[1]
	var mesh := box_mesh(Vector3(0.2, 0.2, 0.2))
	mesh.resource_name = "brick"
	var a := new_mesh_geom(body, "A", mesh)
	var b := new_mesh_geom(body, "B", mesh)
	check("compiles", world.compile())
	check("geoms with one Mesh share one asset", mesh_assets(world) == 1)
	check("named after the mesh", mjcf_elements(world.to_mjcf()).get("Body/A", {}).get("mesh", "") == "brick")

	b.mesh_inertia = SHELL
	world.compile()
	check("different settings need their own asset", mesh_assets(world) == 2)
	check("numbered to keep names unique", mjcf_elements(world.to_mjcf()).get("Body/B", {}).get("mesh", "") == "brick_2")

	b.mesh_inertia = null
	b.max_hull_vertices = 16
	world.compile()
	# MuJoCo's MJCF writer leaves maxhullvert out, so its effect on the compiled
	# hull is checked by import verification instead (test_import).
	check("a different max_hull_vertices needs its own asset too", mesh_assets(world) == 2)
	a.free()
	b.free()
	world.free()


func test_editing_the_mesh() -> void:
	var parts := new_world("Editing")
	var world: Node3D = parts[0]
	var body: Node3D = parts[1]
	var mesh := box_mesh(Vector3(1, 1, 1))
	var geom := new_mesh_geom(body, "Box", mesh)
	geom.density = 1.0
	check_near("1 kg to start", mass_of(world, body), 1.0, 1e-3)

	var before := compiles
	mesh.size = Vector3(2, 1, 1)
	await process_frame
	check("editing the Mesh resource rebuilds the model", compiles != before)
	check_near("with the new volume", mass_of(world, body), 2.0, 1e-3)

	# Once the geom lets go of the mesh, its edits no longer concern it.
	geom.mesh = box_mesh(Vector3(1, 1, 1))
	world.compile()
	before = compiles
	mesh.size = Vector3(3, 1, 1)
	await process_frame
	check("a mesh no longer used is no longer watched", compiles == before)
	world.free()


func test_without_a_mesh() -> void:
	var parts := new_world("NoMesh")
	var world: Node3D = parts[0]
	var body: Node3D = parts[1]
	var keeper := new_node("MujocoGeom", body, "Keeper")  # so the body still has mass
	var empty := new_node("MujocoGeom", body, "Empty")
	empty.shape = MESH
	check("a mesh geom without a mesh doesn't stop the model compiling", world.compile())
	check("it is left out", not mjcf_elements(world.to_mjcf()).has("Body/Empty") and empty.get_mujoco_id() == -1)

	# A mesh with nothing to fill: a single line.
	var arrays := []
	arrays.resize(Mesh.ARRAY_MAX)
	arrays[Mesh.ARRAY_VERTEX] = PackedVector3Array([Vector3.ZERO, Vector3.ONE])
	var lines := ArrayMesh.new()
	lines.add_surface_from_arrays(Mesh.PRIMITIVE_LINES, arrays)
	empty.mesh = lines
	check("nor does one without triangles", world.compile() and not mjcf_elements(world.to_mjcf()).has("Body/Empty"))
	keeper.free()
	world.free()


func test_drawing_and_saving() -> void:
	var parts := new_world("Drawing")
	var world: Node3D = parts[0]
	var body: Node3D = parts[1]
	var mesh := box_mesh(Vector3(1, 2, 3))
	var geom := new_mesh_geom(body, "Box", mesh)
	var visual := geom.get_child(0, true) as MeshInstance3D
	check("a mesh geom draws its mesh", visual != null and visual.mesh == mesh)
	geom.color = Color(0, 1, 0)
	check("in the geom's colour", (visual.material_override as StandardMaterial3D).albedo_color.is_equal_approx(Color(0, 1, 0)))

	geom.owner = null
	var scene := PackedScene.new()
	check("packs into a scene", scene.pack(geom) == OK)
	var copy: Node3D = scene.instantiate()
	check("the mesh survives saving", copy.shape == MESH and copy.mesh is BoxMesh and copy.mesh.size.is_equal_approx(Vector3(1, 2, 3)))
	copy.free()
	world.free()
