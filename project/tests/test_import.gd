extends "res://tests/test_base.gd"
## MujocoImporter: an MJCF file becomes the nodes you would build by hand, and
## whatever can't be represented is reported.

var HINGE: int = ClassDB.class_get_integer_constant("MujocoJoint", "TYPE_HINGE")
var SLIDE: int = ClassDB.class_get_integer_constant("MujocoJoint", "TYPE_SLIDE")
var FREE: int = ClassDB.class_get_integer_constant("MujocoJoint", "TYPE_FREE")
var PLANE: int = ClassDB.class_get_integer_constant("MujocoGeom", "SHAPE_PLANE")
var BOX: int = ClassDB.class_get_integer_constant("MujocoGeom", "SHAPE_BOX")
var CAPSULE: int = ClassDB.class_get_integer_constant("MujocoGeom", "SHAPE_CAPSULE")
var CYLINDER: int = ClassDB.class_get_integer_constant("MujocoGeom", "SHAPE_CYLINDER")
var ELLIPSOID: int = ClassDB.class_get_integer_constant("MujocoGeom", "SHAPE_ELLIPSOID")
var MESH: int = ClassDB.class_get_integer_constant("MujocoGeom", "SHAPE_MESH")


func run() -> void:
	check("MujocoImporter is registered", ClassDB.class_exists("MujocoImporter"))
	test_arm()
	test_unsupported()
	test_meshes_and_inertials()
	test_saving_meshes()
	test_unused_mesh()
	test_classes()
	test_failures()
	test_import_string()
	test_verify()
	test_verify_meshes()


func report_kinds(importer: Object) -> Dictionary:
	var counts := {}
	for entry in importer.get_report():
		counts[entry.kind] = counts.get(entry.kind, 0) + 1
	return counts


func report_mentions(importer: Object, text: String) -> bool:
	return importer.get_report_text().contains(text)


func test_arm() -> void:
	var importer: Object = ClassDB.instantiate("MujocoImporter")
	var world: Node3D = importer.import_file("res://tests/models/arm.xml")
	check("imports", world != null and importer.get_error().is_empty())
	if world == null:
		print(importer.get_error())
		return
	check("the world is named after the model", world.name == "arm")
	check("it is not in the tree yet", not world.is_inside_tree())

	# Options: only the ones the file changes.
	check_near("timestep option", world.get("option_timestep"), 0.004, 1e-12)
	# MuJoCo's "0 0 -5" is 5 m/s^2 downwards: Godot's -y.
	check("gravity option, converted", world.get("option_gravity").is_equal_approx(Vector3(0, -5, 0)))

	# Structure: the same tree as the file.
	check("world-level nodes: the file's classes, then its bodies and geoms", world.get_child_count() == 6
			and world.get_child(0).get_class() == "MujocoDefault")
	var upper: Node3D = world.get_node_or_null("upper")
	var lower: Node3D = world.get_node_or_null("upper/lower")
	check("bodies nest as in the file", upper != null and lower != null
			and upper.get_class() == "MujocoBody" and lower.get_class() == "MujocoBody")
	check("geoms outside any body sit under the world", world.get_node("floor").get_class() == "MujocoGeom")
	check("an unnamed geom gets a default name", world.get_node_or_null("Geom") != null)
	check("joints sit under their body", world.get_node("upper/shoulder").get_class() == "MujocoJoint")
	check("every node is owned by the world, so it saves with it", lower.owner == world and world.get_node("upper/shoulder").owner == world)

	# Poses. MuJoCo (0, 0, 1) is Godot (0, 1, 0).
	check("body position is converted", upper.position.is_equal_approx(Vector3(0, 1, 0)))
	# euler="0 90 0" is a quarter turn about MuJoCo's y, which is Godot's -z.
	check("an euler orientation is resolved", upper.quaternion.is_equal_approx(Quaternion(Vector3(0, 0, -1), PI / 2)))
	check("child body position is relative to its parent", lower.position.is_equal_approx(Vector3(0, 0.4, 0)))

	# Geoms.
	var floor_geom: Node3D = world.get_node("floor")
	check("plane", floor_geom.shape == PLANE and floor_geom.plane_half_size == Vector2(2, 3) and is_equal_approx(floor_geom.grid_spacing, 0.1))
	var box: Node3D = world.get_node("Geom")
	# size="0.1 0.2 0.3" along MuJoCo x, y, z is (0.1, 0.3, 0.2) along Godot's.
	check("box half-extents are laid out along Godot's axes", box.shape == BOX and box.half_extents.is_equal_approx(Vector3(0.1, 0.3, 0.2)))
	check("box position is converted", box.position.is_equal_approx(Vector3(1, 0.3, 0)))

	var upper_geom: Node3D = world.get_node("upper/upper_geom")
	# fromto="0 0 0  0 0 0.4": a capsule 0.4 long, so half-length 0.2, centered
	# 0.2 along the body's z, which is Godot's y.
	check("a capsule given by its ends is resolved", upper_geom.shape == CAPSULE
			and is_equal_approx(upper_geom.radius, 0.05) and is_equal_approx(upper_geom.half_length, 0.2)
			and upper_geom.position.is_equal_approx(Vector3(0, 0.2, 0)))
	check("a value from a default class is imported", upper_geom.color.is_equal_approx(Color(0.2, 0.4, 0.8, 1)))
	check("friction", is_equal_approx(upper_geom.friction_sliding, 0.8) and is_equal_approx(upper_geom.friction_torsional, 0.01)
			and is_equal_approx(upper_geom.friction_rolling, 0.002))
	var lower_geom: Node3D = world.get_node("upper/lower/Geom")
	check("mass and collision masks", is_equal_approx(lower_geom.mass, 0.5) and lower_geom.contype == 2 and lower_geom.conaffinity == 3)
	check_near("density", world.get_node("upper/lower/tip/Geom").density, 500.0, 1e-9)

	# Only what differs from the defaults is stored.
	var ball_geom: Node3D = world.get_node("ball/Geom")
	check("a plain geom stores only what the file changed", ball_geom.get_overrides() == {"radius": 0.1})
	check("unset attributes are not stored", not upper_geom.has_override("density") and not upper_geom.has_override("contype"))

	# Joints.
	var shoulder: Node3D = world.get_node("upper/shoulder")
	check("hinge", shoulder.type == HINGE and not shoulder.has_override("type"))
	# axis="0 1 0" in MuJoCo is Godot (0, 0, -1).
	check("joint axis is converted", shoulder.axis.is_equal_approx(Vector3(0, 0, -1)))
	check("the joint node is left unrotated", shoulder.basis.is_equal_approx(Basis.IDENTITY))
	# range="-45 90" is in degrees in the file.
	check("limits are in radians", shoulder.limited and is_equal_approx(shoulder.range_lower, -PI / 4) and is_equal_approx(shoulder.range_upper, PI / 2))
	check("damping from the default class, and armature", is_equal_approx(shoulder.damping, 0.5) and is_equal_approx(shoulder.armature, 0.01))
	var elbow: Node3D = world.get_node("upper/lower/elbow")
	# range="0 120": a lower limit of 0 is MuJoCo's default, so only the upper is stored.
	check("a second hinge", elbow.type == HINGE and elbow.limited and is_equal_approx(elbow.range_upper, deg_to_rad(120)) and not elbow.has_override("range_lower"))
	var extend: Node3D = world.get_node("upper/lower/tip/extend")
	# axis="0 0 1" is MuJoCo's default axis, so nothing is stored for it.
	check("slide", extend.type == SLIDE and extend.axis.is_equal_approx(Vector3(0, 1, 0)) and not extend.has_override("axis"))
	check("a slide's limits are lengths, unconverted", is_equal_approx(extend.range_lower, -0.1) and is_equal_approx(extend.range_upper, 0.2))
	check("stiffness and springref", is_equal_approx(extend.stiffness, 30) and is_equal_approx(extend.springref, 0.05))
	check("free joint", world.get_node("ball/ball_free").type == FREE)
	check("an unlimited joint is not marked limited", not world.get_node("ball/ball_free").has_override("limited"))

	# Mocap.
	check("mocap body", world.get_node("target").mocap == true and not upper.has_override("mocap"))
	check("cylinder", world.get_node("target/Geom").shape == CYLINDER)
	# size="0.1 0.2 0.3" along MuJoCo x, y, z is (0.1, 0.3, 0.2) along Godot's.
	var egg: Node3D = world.get_node("target/egg")
	check("ellipsoid radii are laid out along Godot's axes", egg.shape == ELLIPSOID and egg.radii.is_equal_approx(Vector3(0.1, 0.3, 0.2)))

	# Names: the compiled model keeps the file's names.
	check("a top-level element needs no name override", upper.get("mujoco_name") == "" and upper.get_mujoco_name() == "upper")
	check("a nested element keeps its name by override", lower.get("mujoco_name") == "lower" and shoulder.get("mujoco_name") == "shoulder")
	add(root, world, "arm")
	check("the imported world compiles", world.is_compiled() and world.get_compile_error().is_empty())
	var elements := mjcf_elements(world.to_mjcf())
	for original_name in ["floor", "upper", "lower", "tip", "shoulder", "elbow", "extend", "upper_geom", "ball", "ball_free", "target", "egg"]:
		check("the compiled model has '%s' under its original name" % original_name, elements.has(original_name))

	# Default classes: kept as in the file, not flattened.
	var link: Node = world.get_node_or_null("main/link")
	check("the file's classes are imported, nested in main", link != null and link.get_parent_class() == world.get_node("main"))
	check("a class holds the file's values for it", link.get("geom/shape") == CAPSULE and is_equal_approx(link.get("geom/radius"), 0.05)
			and is_equal_approx(link.get("joint/damping"), 0.5))
	check("only its own shape's size fields", not link.get_overrides()["geom"].has("half_extents") and not link.get_overrides()["geom"].has("radii"))
	check("main holds nothing the file doesn't change", world.get_node("main").get_overrides().is_empty())
	check("an element keeps its class", upper_geom.default_class == "link")
	check("and doesn't store what its class gives it", not upper_geom.has_override("color") and not upper_geom.has_override("radius"))

	# Report: nothing left out.
	var kinds := report_kinds(importer)
	check("nothing was skipped", kinds.get("skipped_element", 0) == 0 and kinds.get("skipped_attribute", 0) == 0)

	# A geom added to the imported world compiles as it is: the classes don't
	# carry MuJoCo's built-in size of 0.
	var added: Node3D = add(world, ClassDB.instantiate("MujocoGeom"), "Added")
	check("a new geom in an imported world compiles", world.compile())
	world.remove_child(added)
	added.free()
	world.compile()

	# It behaves: the free ball falls.
	world.paused = true
	var ball: Node3D = world.get_node("ball")
	var start_height: float = ball.position.y
	world.step(100)  # 0.4 s at this model's timestep
	check_near("the imported model simulates", ball.position.y, start_height - 0.5 * 5.0 * 0.4 * 0.4, 0.02)
	world.free()


func test_unsupported() -> void:
	var importer: Object = ClassDB.instantiate("MujocoImporter")
	var world: Node3D = importer.import_file("res://tests/models/unsupported.xml")
	check("a file with unsupported features still imports", world != null)
	if world == null:
		print(importer.get_error())
		return

	# What is supported comes through.
	check("the body, joint and box are imported", world.get_node_or_null("base") != null
			and world.get_node_or_null("base/pivot") != null and world.get_node_or_null("base/pad") != null)
	# What isn't is left out, not approximated.
	check("the height field geom is skipped, not replaced", world.get_node_or_null("ground") == null and world.get_child_count() == 1)

	var text: String = importer.get_report_text()
	check("reports the skipped geom by name", text.contains("ground: ") and text.contains("height field"))
	check("the explicit inertial is imported, not reported", world.get_node_or_null("base/Inertial") != null and not text.contains("<inertial>"))
	check("reports gravity compensation", text.contains("gravcomp"))
	check("reports unsupported geom attributes", text.contains("pad: ") and text.contains("condim") and text.contains("margin"))
	check("reports unsupported joint attributes", text.contains("pivot: ") and text.contains("actuatorfrcrange"))
	check("reports option flags", text.contains("<flag>"))
	check("counts skipped actuators", text.contains("2 actuators were skipped"))
	check("counts the skipped sensor and site", text.contains("1 sensor was skipped") and text.contains("1 site was skipped"))

	# The report is data too.
	var report: Array = importer.get_report()
	var well_formed := true
	for entry in report:
		well_formed = well_formed and entry.has("kind") and entry.has("element") and entry.has("message")
	check("every report entry has a kind, an element and a message", well_formed and not report.is_empty())
	var kinds := report_kinds(importer)
	check("entries are classified", kinds.get("skipped_element", 0) == 5 and kinds.get("skipped_attribute", 0) == 4)
	world.free()


func test_verify_meshes() -> void:
	var importer: Object = ClassDB.instantiate("MujocoImporter")
	var path := "res://tests/models/mesh.xml"
	var world: Node3D = importer.import_file(path)
	add(root, world, "VerifyMeshes")
	world.paused = true

	# Meshes are declared in another order than geoms use them, a symmetric mesh
	# (the tetrahedron) has no unique principal axes, and the vertices of the
	# import are already scaled: none of that is a difference.
	var differences: Array = importer.verify_file(world, path)
	check("the mesh model matches its original", differences.is_empty())
	if not differences.is_empty():
		print(importer.differences_to_text(differences))

	# A moved mesh geom: its vertices are elsewhere in the body.
	var hull: Node3D = world.get_node("cart/hull")
	hull.position += Vector3(0.01, 0, 0)
	world.compile()
	var fields := difference_fields(importer.verify_file(world, path))
	check("a moved mesh geom is found by its vertices", fields.has("mesh geom vertices"))
	hull.position -= Vector3(0.01, 0, 0)

	# Another mesh in its place.
	var crate_a: Node3D = world.get_node("crate/crate_a")
	var tetra: Mesh = crate_a.mesh
	crate_a.mesh = hull.mesh
	world.compile()
	fields = difference_fields(importer.verify_file(world, path))
	check("a geom given another mesh is found", fields.has("mesh geom vertices") or fields.has("geom_dataid"))
	crate_a.mesh = tetra

	# An inertial changed, or turned.
	var inertial: Node3D = world.get_node("cart/Inertial")
	var moments: Vector3 = inertial.inertia
	inertial.inertia = moments * 1.1
	world.compile()
	check("changed moments are found", difference_fields(importer.verify_file(world, path)).has("body_inertia"))
	inertial.inertia = moments
	inertial.rotate_y(0.3)
	world.compile()
	fields = difference_fields(importer.verify_file(world, path))
	check("turned principal axes are found", fields.has("body_iquat") or fields.has("body_inertia"))
	inertial.rotate_y(-0.3)

	world.compile()
	check("with everything put back, it matches again", importer.verify_file(world, path).is_empty())

	# Without the only geom that uses it, the mesh is missing too.
	var block: Node3D = world.get_node("cart/Geom")
	world.get_node("cart").remove_child(block)
	world.compile()
	differences = importer.verify_file(world, path)
	check("a mesh missing from the import is named", difference_fields(differences).has("meshes")
			and importer.differences_to_text(differences).contains("'block'"))
	block.free()
	world.free()

	# A primitive geom fitted to a mesh (type="box" mesh="...") is that box.
	# The original keeps the mesh, used only for fitting; the import doesn't
	# need it, and verification doesn't count it.
	var fitted := """
		<mujoco>
			<asset><mesh name="shape" vertex="0 0 0  0.4 0 0  0 0.2 0  0 0 0.1"/></asset>
			<worldbody>
				<geom type="plane" size="1 1 0.1"/>
				<!-- A cylinder uses two size numbers; the third has no effect. -->
				<geom type="cylinder" size="0.05 0.05 0.3" pos="0.5 0 0.05"/>
				<body pos="0 0 0.3"><freejoint/><geom type="box" mesh="shape"/></body>
			</worldbody>
		</mujoco>"""
	var fitted_world: Node3D = importer.import_string(fitted)
	add(root, fitted_world, "Fitted")
	fitted_world.paused = true
	check("a fitted primitive imports as that primitive", fitted_world.get_node("Body/Geom").shape == ClassDB.class_get_integer_constant("MujocoGeom", "SHAPE_BOX"))
	differences = importer.verify_string(fitted_world, fitted)
	check("and matches its original, the fitting mesh and the cylinder's third size notwithstanding", differences.is_empty())
	if not differences.is_empty():
		print(importer.differences_to_text(differences))
	fitted_world.free()


func test_meshes_and_inertials() -> void:
	var importer: Object = ClassDB.instantiate("MujocoImporter")
	var world: Node3D = importer.import_file("res://tests/models/mesh.xml")
	check("a model with meshes and inertials imports", world != null and importer.get_error().is_empty())
	if world == null:
		print(importer.get_error())
		return
	check("with nothing left out", importer.get_report().is_empty())
	check("has_meshes says it made meshes", importer.has_meshes())

	# Inertials: a MujocoInertial under the body, from the compiled model.
	var cart_inertial: Node3D = world.get_node_or_null("cart/Inertial")
	check("an <inertial> becomes a MujocoInertial", cart_inertial != null and cart_inertial.get_class() == "MujocoInertial")
	check_near("its mass", cart_inertial.mass, 3.0, 1e-9)
	# MuJoCo (0.02, 0.01, 0) is Godot (0.02, 0, -0.01).
	check("its center of mass, converted", cart_inertial.position.is_equal_approx(Vector3(0.02, 0, -0.01)))
	check("a full inertia matrix arrives as principal axes (a rotated node)", not cart_inertial.basis.is_equal_approx(Basis.IDENTITY))
	var plate_inertial: Node3D = world.get_node("plate/Inertial")
	# diaginertia="0.1 0.1 0.2" about MuJoCo's x, y, z is (0.1, 0.2, 0.1) about Godot's.
	check("diagonal moments, in Godot's axis order", plate_inertial.inertia.is_equal_approx(Vector3(0.1, 0.2, 0.1)))
	check("a body without <inertial> gets none", world.get_node_or_null("crate/Inertial") == null)

	# Mesh geoms.
	var hull: Node3D = world.get_node("cart/hull")
	check("a mesh geom", hull.shape == MESH and hull.mesh is ArrayMesh)
	check("its mesh is named after the asset", hull.mesh.resource_name == "wedge")
	# The wedge is 1 x 0.5 x 1 in its file, scaled by 0.5, so 0.5 x 0.25 x 0.5,
	# but turned to its principal axes: compare the sorted extents.
	var extents: Array = [hull.mesh.get_aabb().size.x, hull.mesh.get_aabb().size.y, hull.mesh.get_aabb().size.z]
	extents.sort()
	check("its vertices are scaled", is_equal_approx(extents[0], 0.25) and extents[2] <= 0.71)
	check("an unnamed mesh is named after its file", world.get_node("cart/Geom").mesh.resource_name == "block")
	var crate_a: Node3D = world.get_node("crate/crate_a")
	var crate_b: Node3D = world.get_node("crate/crate_b")
	check("geoms sharing a mesh share one resource", crate_a.mesh == crate_b.mesh and crate_a.mesh != null)
	check("the asset's inertia setting", crate_a.mesh_inertia == 3)
	check("and maxhullvert", crate_a.max_hull_vertices == 4)
	check("defaults are not stored", not hull.has_override("mesh_inertia") and not hull.has_override("max_hull_vertices"))

	add(root, world, "Meshes")
	world.paused = true
	check("the imported world compiles (the plate's moments on the limit included)", world.is_compiled())
	world.step(100)
	check("and simulates", not world.has_simulation_error())
	world.free()


func test_saving_meshes() -> void:
	var importer: Object = ClassDB.instantiate("MujocoImporter")
	var world: Node3D = importer.import_file("res://tests/models/mesh.xml")
	var directory := "user://test_import_meshes"
	check("save_meshes succeeds", importer.save_meshes(directory) == OK)
	for mesh_name in ["wedge", "block", "tetra"]:
		check("%s is saved" % mesh_name, FileAccess.file_exists(directory.path_join(mesh_name + ".res")))
	var hull: Node3D = world.get_node("cart/hull")
	check("the geoms now use the saved files", hull.mesh.resource_path == directory.path_join("wedge.res"))

	var scene := PackedScene.new()
	scene.pack(world)
	var scene_path := "user://test_import_meshes.tscn"
	ResourceSaver.save(scene, scene_path)
	var text := FileAccess.get_file_as_string(scene_path)
	check("the scene refers to the mesh files", text.contains("wedge.res") and text.contains("ext_resource"))
	check("and doesn't embed them", not text.contains('[sub_resource type="ArrayMesh"'))

	# A second save doesn't overwrite the first.
	check("saving again succeeds", importer.save_meshes(directory) == OK)
	check("into numbered files", FileAccess.file_exists(directory.path_join("wedge_2.res")))

	for file in DirAccess.get_files_at(directory):
		DirAccess.remove_absolute(ProjectSettings.globalize_path(directory.path_join(file)))
	DirAccess.remove_absolute(ProjectSettings.globalize_path(directory))
	DirAccess.remove_absolute(ProjectSettings.globalize_path(scene_path))
	world.free()

	# A model without meshes saves nothing, and makes no folder.
	var plain: Object = ClassDB.instantiate("MujocoImporter")
	var arm: Node3D = plain.import_file("res://tests/models/arm.xml")
	check("no meshes, has_meshes says so", not plain.has_meshes())
	check("and save_meshes makes no folder", plain.save_meshes("user://test_no_meshes") == OK and not DirAccess.dir_exists_absolute("user://test_no_meshes"))
	arm.free()


func test_unused_mesh() -> void:
	var importer: Object = ClassDB.instantiate("MujocoImporter")
	var world: Node3D = importer.import_string("""
		<mujoco>
			<asset>
				<mesh name="used" vertex="0 0 0  1 0 0  0 1 0  0 0 1"/>
				<mesh name="spare" vertex="0 0 0  1 0 0  0 1 0  0 0 1"/>
			</asset>
			<worldbody><geom type="mesh" mesh="used"/></worldbody>
		</mujoco>""")
	check("an unused mesh is reported", importer.get_report_text().contains("1 mesh was left out"))
	world.free()


func test_classes() -> void:
	# Angles in a class are in the file's units until MuJoCo compiles an element
	# of it; the class's are converted by the class's joint type. A slide joint
	# using the same class takes the range as a length, and keeps its own.
	var xml := """
		<mujoco>
			<default>
				<joint range="-1 1"/>
				<default class="hinged"><joint type="hinge" range="0 90" damping="1"/></default>
				<default class="robot/arm"><geom density="300"/>
					<default class="robot/arm/tip"><geom density="100"/></default>
				</default>
			</default>
			<worldbody>
				<body name="a" childclass="robot/arm">
					<joint name="pivot" class="hinged"/>
					<joint name="slider" class="hinged" type="slide"/>
					<geom size="0.1"/>
					<body name="b"><geom class="robot/arm/tip" size="0.1"/></body>
				</body>
				<!-- <freejoint> takes nothing from classes, main's range included. -->
				<body name="loose" pos="2 0 0"><freejoint/><geom size="0.1"/></body>
			</worldbody>
		</mujoco>"""
	var importer: Object = ClassDB.instantiate("MujocoImporter")
	var world: Node3D = importer.import_string(xml)
	var hinged: Node = world.find_default_class("hinged")
	check("a class's angle is converted to radians", hinged != null and is_equal_approx(hinged.get("joint/range_upper"), PI / 2))
	var arm: Node = world.find_default_class("robot/arm")
	check("a class name a node can't have is kept as class_name", arm != null and arm.class_name == "robot/arm" and not String(arm.name).contains("/"))
	check("nesting is kept", world.find_default_class("robot/arm/tip").get_parent_class() == arm)
	check("a body keeps its childclass", world.get_node("a").child_class == "robot/arm")
	check("an element covered by its body's childclass doesn't name it", world.get_node("a/Geom").default_class == "")
	check("an element with a class of its own names it", world.get_node("a/b/Geom").default_class == "robot/arm/tip")
	var slider: Node3D = world.get_node("a/slider")
	check("a slide joint of the class keeps its own range, as a length", is_equal_approx(slider.range_upper, 90.0))
	check("the hinge takes the class's", not world.get_node("a/pivot").has_override("range_upper"))
	add(root, world, "Classes")
	world.paused = true
	var differences: Array = importer.verify_string(world, xml)
	check("the classed model matches its original, its free joint included", differences.is_empty())
	if not differences.is_empty():
		print(importer.differences_to_text(differences))
	world.free()


func test_failures() -> void:
	var importer: Object = ClassDB.instantiate("MujocoImporter")
	check("a missing file gives null", importer.import_file("res://tests/models/no_such_file.xml") == null)
	check("and an error", importer.get_error().contains("no_such_file.xml"))
	check("malformed XML gives null", importer.import_string("<mujoco><worldbody>") == null and not importer.get_error().is_empty())
	# Parses, but a zero-size sphere doesn't compile.
	check("a model that doesn't compile gives null", importer.import_string("<mujoco><worldbody><geom size='0'/></worldbody></mujoco>") == null)
	check("with MuJoCo's reason", importer.get_error().contains("size"))
	# A good import after a failed one clears the error.
	var world: Node3D = importer.import_string("<mujoco><worldbody><geom size='1'/></worldbody></mujoco>")
	check("the error is cleared by a later success", world != null and importer.get_error().is_empty())
	world.free()


func test_import_string() -> void:
	var importer: Object = ClassDB.instantiate("MujocoImporter")
	var world: Node3D = importer.import_string("""
		<mujoco>
			<worldbody>
				<body name="a"><geom size="0.2"/>
					<body name="a2"><geom size="0.1"/></body>
				</body>
			</worldbody>
		</mujoco>""")
	check("imports from text", world != null and world.get_node_or_null("a/a2/Geom") != null)
	check("an unnamed model gets a default world name", world.name == "MujocoWorld")
	check("an empty report for a fully supported model", importer.get_report().is_empty() and importer.get_report_text().is_empty())

	# Saving the result as a scene and loading it gives the same tree.
	var scene := PackedScene.new()
	check("the imported world packs into a scene", scene.pack(world) == OK)
	var copy: Node3D = scene.instantiate()
	check("the saved scene has the whole tree", copy.get_node_or_null("a/a2/Geom") != null
			and copy.get_node("a/a2").get("mujoco_name") == "a2"
			and is_equal_approx(copy.get_node("a/a2/Geom").radius, 0.1))
	world.free()
	copy.free()


func difference_fields(differences: Array) -> Array:
	var fields := []
	for entry in differences:
		fields.append(entry.field)
	return fields


func test_verify() -> void:
	var importer: Object = ClassDB.instantiate("MujocoImporter")
	var path := "res://tests/models/arm.xml"

	# A fully supported model matches its original in every field, and behaves the same.
	var world: Node3D = importer.import_file(path)
	add(root, world, "VerifyArm")
	world.paused = true
	var differences: Array = importer.verify_file(world, path)
	check("the arm model matches its original exactly", differences.is_empty())
	check("which reads as 'No differences.'", importer.differences_to_text(differences) == "No differences.")
	check("verifying leaves the world's own simulation alone", is_equal_approx(world.get_time(), 0.0))

	# verify() notices changes. Each of these alters the imported tree, then checks again.
	world.get_node("ball/Geom").radius = 0.2
	world.compile()
	var fields := difference_fields(importer.verify_file(world, path))
	check("a changed geom size is found", fields.has("geom_size"))
	check("and so is the mass that follows from it", fields.has("body_mass"))
	world.get_node("ball/Geom").radius = 0.1

	world.get_node("upper/shoulder").damping = 0.7
	world.compile()
	fields = difference_fields(importer.verify_file(world, path))
	# The arm swings under gravity, so its damping changes the motion too.
	check("a changed joint attribute is found, with its effect and nothing else", fields == ["dof_damping", "simulation"])
	world.get_node("upper/shoulder").damping = 0.5

	world.get_node("upper/lower/tip/extend").stiffness = 300
	world.compile()
	fields = difference_fields(importer.verify_file(world, path))
	check("a change that alters the motion shows up in the simulation", fields.has("jnt_stiffness") and fields.has("simulation"))
	world.get_node("upper/lower/tip/extend").stiffness = 30

	world.get_node("upper/lower").set("mujoco_name", "forearm")
	world.compile()
	differences = importer.verify_file(world, path)
	check("a changed name is found", difference_fields(differences) == ["body names"]
			and differences[0].message.contains("'lower' is 'forearm'"))
	world.get_node("upper/lower").set("mujoco_name", "lower")

	world.set("option_timestep", 0.001)
	fields = difference_fields(importer.verify_file(world, path))
	check("a changed option is found", fields.has("opt"))
	world.set("option_timestep", 0.004)

	world.get_node("ball").position += Vector3(0, 0.01, 0)
	world.compile()
	fields = difference_fields(importer.verify_file(world, path))
	check("a moved body is found", fields.has("body_pos"))
	world.get_node("ball").position -= Vector3(0, 0.01, 0)

	world.compile()
	check("with everything put back, it matches again", importer.verify_file(world, path).is_empty())

	# Removing something changes the counts, reported once each.
	var ball: Node3D = world.get_node("ball")
	world.remove_child(ball)
	world.compile()
	fields = difference_fields(importer.verify_file(world, path))
	check("a missing body is reported as a difference in counts", fields.has("nbody") and fields.has("njnt") and fields.has("ngeom"))
	check("without a cascade of array differences", not fields.has("body_pos") and not fields.has("geom_size"))
	ball.free()
	world.free()

	# A model with unsupported features imports, and verify says what is different.
	path = "res://tests/models/unsupported.xml"
	world = importer.import_file(path)
	add(root, world, "VerifyUnsupported")
	differences = importer.verify_file(world, path)
	fields = difference_fields(differences)
	check("the skipped geom shows as a difference in counts", fields.has("ngeom"))
	check("the skipped actuators too", fields.has("nu"))
	var well_formed := true
	for entry in differences:
		well_formed = well_formed and entry.has("field") and entry.has("message") and entry.has("count") and entry.has("max_difference")
	check("every difference has a field, a message, a count and a size", well_formed)

	# The check itself can fail.
	check("verifying against a missing file reports an error",
			difference_fields(importer.verify_file(world, "res://tests/models/no_such_file.xml")) == ["error"])
	var loose: Node3D = importer.import_string("<mujoco><worldbody><geom size='1'/></worldbody></mujoco>")
	differences = importer.verify_string(loose, "<mujoco><worldbody><geom size='1'/></worldbody></mujoco>")
	check("verifying a world that isn't compiled reports an error", difference_fields(differences) == ["error"] and differences[0].message.contains("scene tree"))
	add(root, loose, "Loose")
	check("verify_string works from text", importer.verify_string(loose, "<mujoco><worldbody><geom size='1'/></worldbody></mujoco>").is_empty())
	loose.free()
	world.free()
