extends "res://tests/test_base.gd"
## MujocoDefault: default classes that geoms and joints inherit values from.

var FREE: int = ClassDB.class_get_integer_constant("MujocoJoint", "TYPE_FREE")
var SLIDE: int = ClassDB.class_get_integer_constant("MujocoJoint", "TYPE_SLIDE")
var CAPSULE: int = ClassDB.class_get_integer_constant("MujocoGeom", "SHAPE_CAPSULE")

var compiles := 0


func new_node(type: String, parent: Node, node_name: String) -> Node:
	return add(parent, ClassDB.instantiate(type), node_name)


func new_world(world_name: String) -> Node3D:
	var world: Node3D = new_node("MujocoWorld", root, world_name)
	world.paused = true
	world.set("option_gravity", Vector3.ZERO)
	world.connect("compiled", func(): compiles += 1)
	return world


## Each <default> element of an MJCF string: its class name (or "main" for the
## root) and the class it is in.
func mjcf_classes(xml: String) -> Dictionary:
	var classes := {}
	var stack := []
	var parser := XMLParser.new()
	parser.open_buffer(xml.to_utf8_buffer())
	while parser.read() == OK:
		var type := parser.get_node_type()
		if type != XMLParser.NODE_ELEMENT and type != XMLParser.NODE_ELEMENT_END:
			continue
		if parser.get_node_name() != "default":
			continue
		if type == XMLParser.NODE_ELEMENT:
			var name := parser.get_named_attribute_value_safe("class")
			name = "main" if name.is_empty() else name
			classes[name] = stack.back() if not stack.is_empty() else ""
			if not parser.is_empty():
				stack.push_back(name)
		else:
			stack.pop_back()
	return classes


func run() -> void:
	check("MujocoDefault is registered", ClassDB.class_exists("MujocoDefault"))
	test_inheritance()
	test_choosing_a_class()
	test_names()
	test_in_the_model()
	test_inspector_and_saving()
	await test_live()
	await test_editing_rebuilds()


func test_inheritance() -> void:
	var world := new_world("Inheritance")
	var main_class: Node = new_node("MujocoDefault", world, "main")
	var arm: Node = new_node("MujocoDefault", main_class, "arm")
	var body: Node3D = new_node("MujocoBody", world, "Body")
	var plain: Node3D = new_node("MujocoGeom", body, "Plain")
	var classed: Node3D = new_node("MujocoGeom", body, "Classed")
	classed.default_class = "arm"

	check("main is the root class", main_class.is_main() and main_class.get_parent_class() == null)
	check("a nested class inherits from the class it is in", arm.get_parent_class() == main_class)
	check_near("with no class values, MuJoCo's default", plain.density, 1000.0, 1e-9)

	main_class.set("geom/density", 500.0)
	check_near("an element without a class takes main's value", plain.density, 500.0, 1e-9)
	check_near("so does one whose class inherits it", classed.density, 500.0, 1e-9)
	check("which is not stored on the element", not plain.has_override("density"))
	check_near("the class reports the value", main_class.get("geom/density"), 500.0, 1e-9)

	arm.set("geom/density", 200.0)
	check_near("a nested class's own value wins over its parent's", classed.density, 200.0, 1e-9)
	check_near("and doesn't reach elements of other classes", plain.density, 500.0, 1e-9)
	check_near("a class shows its parent's value until it sets its own", arm.get("joint/damping"), 0.0, 1e-9)

	classed.density = 50.0
	check_near("an element's own value wins over its class's", classed.density, 50.0, 1e-9)
	classed.density = null
	check_near("removing it brings the class's back", classed.density, 200.0, 1e-9)

	# A top-level class other than main inherits from main.
	var hand: Node = new_node("MujocoDefault", world, "hand")
	check("a top-level class inherits from main", hand.get_parent_class() == main_class)
	check_near("and so has main's values", hand.get("geom/density"), 500.0, 1e-9)
	world.free()


func test_choosing_a_class() -> void:
	var world := new_world("Choosing")
	new_node("MujocoDefault", world, "main")
	var arm: Node = new_node("MujocoDefault", world, "arm")
	var finger: Node = new_node("MujocoDefault", world, "finger")
	arm.set("joint/damping", 2.0)
	finger.set("joint/damping", 5.0)

	var upper: Node3D = new_node("MujocoBody", world, "Upper")
	upper.child_class = "arm"
	var shoulder: Node3D = new_node("MujocoJoint", upper, "Shoulder")
	var lower: Node3D = new_node("MujocoBody", upper, "Lower")
	var elbow: Node3D = new_node("MujocoJoint", lower, "Elbow")
	var tip: Node3D = new_node("MujocoJoint", lower, "Tip")
	tip.default_class = "finger"

	check("a body's child_class applies to its joints", shoulder.get_used_class() == arm)
	check("and to those of the bodies below it", elbow.get_used_class() == arm)
	check("an element's own default_class wins", tip.get_used_class() == finger and is_equal_approx(tip.damping, 5.0))
	lower.child_class = "finger"
	check("a nearer body's child_class wins", elbow.get_used_class() == finger)

	tip.default_class = "nonexistent"
	check("an unknown class falls back to main", tip.get_used_class().get_class_name() == "main")

	var other: Node3D = new_node("MujocoJoint", world, "Loose")
	check("an element in no classed body uses main", other.get_used_class().is_main())
	check("bodies have no default_class of their own", upper.get_property_list().filter(
			func(p): return p.name == "default_class" and p.usage & PROPERTY_USAGE_EDITOR).is_empty())
	world.free()

	# Without main, an element without a class has none.
	var bare := new_world("Bare")
	var geom: Node3D = new_node("MujocoGeom", bare, "Geom")
	check("without a main class, no class", geom.get_used_class() == null)
	bare.free()


func test_names() -> void:
	var world := new_world("Names")
	var a: Node = new_node("MujocoDefault", world, "robot_collision")
	a.class_name = "robot/collision"
	a.set("geom/density", 300.0)
	var geom: Node3D = new_node("MujocoGeom", world, "Geom")
	geom.default_class = "robot/collision"
	check("class_name stands in for the node name", geom.get_used_class() == a and is_equal_approx(geom.density, 300.0))

	var twin: Node = new_node("MujocoDefault", world, "Twin")
	twin.class_name = "robot/collision"
	twin.set("geom/density", 900.0)
	check("of two classes with one name, the first wins", geom.get_used_class() == a)

	var misplaced: Node = new_node("MujocoDefault", new_node("Node3D", world, "Group"), "Misplaced")
	check("a class under a plain node is not a class of the world", world.find_default_class("Misplaced") == null)
	world.free()


func test_in_the_model() -> void:
	var world := new_world("Model")
	var main_class: Node = new_node("MujocoDefault", world, "main")
	var light: Node = new_node("MujocoDefault", main_class, "light")
	var dense: Node = new_node("MujocoDefault", world, "dense")
	main_class.set("geom/density", 500.0)
	light.set("geom/density", 100.0)
	dense.set("geom/density", 2000.0)

	var heavy: Node3D = new_node("MujocoBody", world, "Heavy")
	new_node("MujocoJoint", heavy, "Free").type = FREE
	new_node("MujocoGeom", heavy, "Geom").radius = 0.1
	var feather: Node3D = new_node("MujocoBody", world, "Feather")
	feather.position = Vector3(2, 0, 0)  # apart, so they don't collide
	feather.child_class = "light"
	new_node("MujocoJoint", feather, "Free").type = FREE
	new_node("MujocoGeom", feather, "Geom").radius = 0.1
	# In a "light" body, but naming a class of its own. (MuJoCo's MJCF writer
	# never writes class="main", so naming main can't be seen in to_mjcf().)
	var stone: Node3D = new_node("MujocoGeom", feather, "Stone")
	stone.default_class = "dense"
	stone.radius = 0.1
	stone.position = Vector3(0, 0, 1)
	stone.contype = 0
	stone.conaffinity = 0
	check("compiles", world.compile())

	var xml: String = world.to_mjcf()
	var classes := mjcf_classes(xml)
	check("the spec has the class tree", classes.get("light", "missing") == "main")
	check("bodies keep their child_class", mjcf_elements(xml)["Feather"].get("childclass", "") == "light")
	check("an element naming another class than its body's keeps it", mjcf_elements(xml)["Feather/Stone"].get("class", "") == "dense")
	check("an inherited value isn't written on the element", not mjcf_elements(xml)["Heavy/Geom"].has("density"))

	# The masses follow: a 0.1 m ball is 4.19e-3 m^3.
	var volume := 4.0 / 3.0 * PI * 0.001
	for case in [["Heavy", 500.0], ["Feather", 100.0 + 2000.0]]:  # the feather carries a dense stone
		var body: Node3D = world.get_node(case[0])
		world.reset()
		body.applied_force = Vector3(1, 0, 0)
		world.step(500)
		check_near("%s's mass is from its class's density" % case[0], 1.0 / body.get_linear_velocity().x, case[1] * volume, 1e-4)
		body.applied_force = Vector3.ZERO
	world.free()


func test_inspector_and_saving() -> void:
	var world := new_world("Inspector")
	var c: Node = new_node("MujocoDefault", world, "c")
	var names := c.get_property_list().map(func(p): return p.name)
	check("the inspector has a geom section", names.has("geom/density") and names.has("geom/radius"))
	check("and a joint section", names.has("joint/damping") and names.has("joint/axis"))
	check("a class shows every shape's size fields", names.has("geom/half_extents") and names.has("geom/radii"))
	check("nothing set, nothing to revert", not c.property_can_revert("geom/density"))
	c.set("geom/density", 10.0)
	check("a value set can be reverted", c.property_can_revert("geom/density"))
	c.set("geom/density", null)
	check("reverting removes it", c.get_overrides().is_empty())

	c.set("geom/shape", CAPSULE)
	c.set("joint/damping", 3.0)
	c.class_name = "c/1"
	var body: Node3D = new_node("MujocoBody", world, "Body")
	body.child_class = "c/1"
	var joint: Node3D = new_node("MujocoJoint", body, "Joint")
	joint.default_class = "c/1"
	for node in [c, body, joint]:
		node.owner = world

	var scene := PackedScene.new()
	check("packs into a scene", scene.pack(world) == OK)
	var copy: Node3D = scene.instantiate()
	var copied_class: Node = copy.get_node("c")
	check("class values survive saving", copied_class.get_overrides() == {"geom": {"shape": CAPSULE}, "joint": {"damping": 3.0}})
	check("and its class_name", copied_class.class_name == "c/1")
	check("a body's child_class survives", copy.get_node("Body").child_class == "c/1")
	check("an element's default_class survives", copy.get_node("Body/Joint").default_class == "c/1")
	copy.free()
	world.free()


func test_live() -> void:
	var world := new_world("Live")
	var slides: Node = new_node("MujocoDefault", world, "slides")
	slides.set("joint/type", SLIDE)
	var joints := []
	for i in 2:
		var body: Node3D = new_node("MujocoBody", world, "Body%d" % i)
		body.position = Vector3(i, 0, 0)
		var joint: Node3D = new_node("MujocoJoint", body, "Slide")
		joint.default_class = "slides"
		var geom: Node3D = new_node("MujocoGeom", body, "Geom")
		geom.radius = 0.1
		geom.mass = 1.0
		joints.append(joint)
	joints[1].damping = 0.0  # its own value: unaffected by the class
	world.compile()
	check("joints take their type from the class", joints[0].type == SLIDE)

	for joint in joints:
		joint.joint_velocity = 1.0
	var before := compiles
	slides.set("joint/damping", 2.0)
	await process_frame
	check("changing a class's damping doesn't rebuild the model", compiles == before)
	check_near("the joints inheriting it have it", joints[0].damping, 2.0, 1e-12)
	world.step(500)
	# 1 kg, damping 2: the velocity falls by e^-2 in a second.
	check_near("and it takes effect in the simulation", joints[0].joint_velocity, exp(-2.0), 1e-3)
	check_near("a joint with its own value is untouched", joints[1].joint_velocity, 1.0, 1e-6)

	# Type shapes the model: a rebuild.
	slides.set("joint/type", null)
	await process_frame
	check("a change that can't be live rebuilds", compiles != before)
	world.free()


func test_editing_rebuilds() -> void:
	var world := new_world("Editing")
	var c: Node = new_node("MujocoDefault", world, "main")
	new_node("MujocoGeom", world, "Geom")
	world.compile()
	var before := compiles
	c.class_name = "renamed"
	await process_frame
	check("renaming a class rebuilds", compiles != before)
	before = compiles
	world.remove_child(c)
	await process_frame
	check("removing one does too", compiles != before)
	c.free()
	world.free()
