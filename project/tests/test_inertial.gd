extends "res://tests/test_base.gd"
## MujocoInertial: a body's mass and inertia given explicitly, replacing what
## its geoms would give it.

var FREE: int = ClassDB.class_get_integer_constant("MujocoJoint", "TYPE_FREE")

var compiles := 0


func new_node(type: String, parent: Node, node_name: String) -> Node3D:
	return add(parent, ClassDB.instantiate(type), node_name)


## A world without gravity holding one free body with a 1 kg ball geom.
func new_world(world_name: String) -> Array:
	var world := new_node("MujocoWorld", root, world_name)
	world.paused = true
	world.set("option_gravity", Vector3.ZERO)
	world.connect("compiled", func(): compiles += 1)
	var body := new_node("MujocoBody", world, "Body")
	new_node("MujocoJoint", body, "Free").type = FREE
	var geom := new_node("MujocoGeom", body, "Geom")
	geom.radius = 0.1
	geom.mass = 1.0
	return [world, body]


## The attributes of the <inertial> element of the body called body_name in an
## MJCF string; empty if it has none.
func inertial_of(xml: String, body_name: String) -> Dictionary:
	var parser := XMLParser.new()
	parser.open_buffer(xml.to_utf8_buffer())
	var in_body := false
	while parser.read() == OK:
		if parser.get_node_type() != XMLParser.NODE_ELEMENT:
			continue
		if parser.get_node_name() == "body":
			in_body = parser.get_named_attribute_value_safe("name") == body_name
		elif in_body and parser.get_node_name() == "inertial":
			var attributes := {}
			for i in parser.get_attribute_count():
				attributes[parser.get_attribute_name(i)] = parser.get_attribute_value(i)
			return attributes
	return {}


## How fast the body speeds up under a steady force: force / mass.
func acceleration(world: Node3D, body: Node3D, force: Vector3) -> float:
	world.reset()
	body.applied_force = force
	world.step(500)  # 1 s at the default 2 ms timestep
	var speed: float = body.get_linear_velocity().length()
	body.applied_force = Vector3.ZERO
	return speed


func run() -> void:
	check("MujocoInertial is registered", ClassDB.class_exists("MujocoInertial"))
	test_defaults()
	test_in_the_model()
	test_replaces_geom_mass()
	test_placement_warnings()
	await test_live()
	test_saving()


func test_defaults() -> void:
	var inertial: Node3D = ClassDB.instantiate("MujocoInertial")
	check_near("default mass", inertial.mass, 1.0, 1e-12)
	check("default inertia", inertial.inertia.is_equal_approx(Vector3(0.01, 0.01, 0.01)))
	check("nothing stored for a new inertial", inertial.get_overrides().is_empty())
	# A 1 kg box with moments 0.01 has half-sides sqrt(3 * 0.01 / 2) = 0.1225.
	check("the equivalent box", inertial.get_equivalent_box_half_extents().is_equal_approx(Vector3.ONE * sqrt(0.015)))
	inertial.inertia = Vector3(1, 0.1, 0.1)  # one moment larger than the other two together
	check("moments no box has give a zero side, not NaN", inertial.get_equivalent_box_half_extents().x == 0.0)
	inertial.free()


func test_in_the_model() -> void:
	var parts := new_world("InModel")
	var world: Node3D = parts[0]
	var body: Node3D = parts[1]
	check("a body without an inertial has none in the model", world.compile() and inertial_of(world.to_mjcf(), "Body").is_empty())

	var inertial := new_node("MujocoInertial", body, "Inertial")
	inertial.mass = 2.5
	# Moments about Godot's x, y, z are MuJoCo's x, z, y.
	inertial.inertia = Vector3(0.1, 0.3, 0.2)
	# Godot (0, 1, -2) is MuJoCo (0, 2, 1).
	inertial.position = Vector3(0, 1, -2)
	check("compiles", world.compile())
	var attributes := inertial_of(world.to_mjcf(), "Body")
	check("the body has an inertial", not attributes.is_empty())
	check_numbers("mass", attributes.get("mass", ""), "2.5")
	check_numbers("moments, in MuJoCo's axis order", attributes.get("diaginertia", ""), "0.1 0.2 0.3")
	check_numbers("centre of mass, converted", attributes.get("pos", ""), "0 2 1")

	# Rotating the node turns the principal axes. A quarter turn about Godot's
	# y is a quarter turn about MuJoCo's z.
	inertial.position = Vector3.ZERO
	inertial.rotation = Vector3(0, PI / 2, 0)
	world.compile()
	check_numbers("principal axes, from the node's rotation", inertial_of(world.to_mjcf(), "Body").get("quat", ""),
			"%f 0 0 %f" % [cos(PI / 4), sin(PI / 4)], 1e-5)
	check("its id is its body's", inertial.get_mujoco_id() == body.get_mujoco_id() and inertial.get_mujoco_id() >= 0)

	# Those moments sit exactly on MuJoCo's limit (0.1 + 0.2 = 0.3), like a flat
	# plate's. Rounded to single precision they land a hair past it; they still
	# compile. Clearly impossible moments don't.
	inertial.inertia = Vector3(1, 0.1, 0.1)
	check("moments clearly past the limit are left for MuJoCo to refuse", not world.compile())
	inertial.inertia = Vector3(0.1, 0.3, 0.2)
	check("moments on the limit compile", world.compile())
	world.free()


func test_replaces_geom_mass() -> void:
	var parts := new_world("Mass")
	var world: Node3D = parts[0]
	var body: Node3D = parts[1]
	world.compile()
	# 2 N on the 1 kg geom: 2 m/s after a second.
	check_near("without an inertial, the geom's mass counts", acceleration(world, body, Vector3(2, 0, 0)), 2.0, 1e-3)

	var inertial := new_node("MujocoInertial", body, "Inertial")
	inertial.mass = 4.0
	world.compile()
	check_near("with one, its mass replaces the geom's", acceleration(world, body, Vector3(2, 0, 0)), 0.5, 1e-3)
	world.free()


func test_placement_warnings() -> void:
	var parts := new_world("Placement")
	var world: Node3D = parts[0]
	var body: Node3D = parts[1]

	# Directly under the world: no body to describe.
	var loose := new_node("MujocoInertial", world, "Loose")
	check("an inertial under the world has no body", loose.get_body() == null and not loose.is_in_effect())
	check("the model still compiles", world.compile() and loose.get_mujoco_id() == -1)

	# Plain nodes in between are looked through.
	var group := new_node("Node3D", body, "Group")
	var first := new_node("MujocoInertial", group, "First")
	check("an inertial below a plain node belongs to the body", first.get_body() == body and first.is_in_effect())

	# A second one in the same body is ignored.
	var second := new_node("MujocoInertial", body, "Second")
	second.mass = 9.0
	check("a second inertial is not in effect", not second.is_in_effect() and first.is_in_effect())
	check("the first one's mass is used", world.compile() and inertial_of(world.to_mjcf(), "Body").get("mass", "") == "1")
	check("the second has no id", second.get_mujoco_id() == -1)

	# Under a geom it is not part of the model at all.
	var under_geom := new_node("MujocoInertial", body.get_node("Geom"), "UnderGeom")
	check("an inertial under a geom has no body", under_geom.get_body() == null)
	world.free()


func test_live() -> void:
	var parts := new_world("Live")
	var world: Node3D = parts[0]
	var body: Node3D = parts[1]
	var inertial := new_node("MujocoInertial", body, "Inertial")
	inertial.mass = 2.0
	world.compile()

	body.applied_force = Vector3(2, 0, 0)
	world.step(500)
	check_near("1 m/s after a second at 2 kg", body.get_linear_velocity().x, 1.0, 1e-3)

	# Halving the mass doubles the acceleration, without a rebuild.
	var before := compiles
	var time_before: float = world.get_time()
	inertial.mass = 1.0
	await process_frame
	check("changing mass doesn't rebuild the model", compiles == before)
	check_near("so time carries on", world.get_time(), time_before, 1e-12)
	world.step(500)
	check_near("and the body now gains 2 m/s a second", body.get_linear_velocity().x, 3.0, 1e-3)

	# Moments, the same way: 1 N m about Godot's y on a moment of 0.5 gives 2 rad/s^2.
	inertial.inertia = Vector3(0.5, 0.5, 0.5)
	await process_frame
	check("changing inertia doesn't rebuild either", compiles == before)
	body.applied_force = Vector3.ZERO
	var spin_before: float = body.get_angular_velocity().y
	body.applied_torque = Vector3(0, 1, 0)
	world.step(500)
	check_near("and the new moments take effect", body.get_angular_velocity().y - spin_before, 2.0, 1e-3)

	# Moving it is a different model: rebuilt, like any move.
	inertial.position = Vector3(0.1, 0, 0)
	await process_frame
	check("moving the inertial rebuilds", compiles != before)
	world.free()


func test_saving() -> void:
	var inertial: Node3D = ClassDB.instantiate("MujocoInertial")
	inertial.mass = 3.0
	var scene := PackedScene.new()
	check("packs into a scene", scene.pack(inertial) == OK)
	var copy: Node3D = scene.instantiate()
	check("mass survives saving", is_equal_approx(copy.mass, 3.0) and not copy.has_override("inertia"))
	inertial.free()
	copy.free()
