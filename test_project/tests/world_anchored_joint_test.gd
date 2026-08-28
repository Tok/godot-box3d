extends SceneTree

# A joint with only ONE body attached — hinged to the world.
#
# Godot's Joint3D takes two node paths and neither is required. Set one and the joint is
# anchored to the world, which it tells the server by passing an EMPTY RID for the other
# side. This is not an exotic case: a door hinged to a doorframe that is not itself a
# physics body is the everyday use of HingeJoint3D, and a swinging sign, a lever and a
# hanging lamp are all the same shape of thing.
#
# It fails quietly when unsupported. The joint is simply never created, so the body is
# free: the door does not hang, it falls over. The only trace is an error about a null
# parameter, from a stack that names the joint rather than the door.
#
# Checks both orders, because Godot swaps the bodies when only node_b is set and the two
# paths through _configure_joint are not the same code.

var frames: int = 0
var failures: int = 0
var door_b: RigidBody3D    # only node_b set
var door_a: RigidBody3D    # only node_a set
var free_body: RigidBody3D # control: no joint at all

const HANG_Y: float = 2.0


func _hinge_door(x: float, use_node_b: bool) -> RigidBody3D:
	var door := RigidBody3D.new()
	var cs := CollisionShape3D.new()
	var box := BoxShape3D.new()
	box.size = Vector3(0.9, 1.8, 0.1)
	cs.shape = box
	door.add_child(cs)
	door.position = Vector3(x, HANG_Y, 0)
	root.add_child(door)

	var hinge := HingeJoint3D.new()
	# On the hinge line at the top edge of the leaf, axis vertical.
	hinge.position = Vector3(x - 0.45, HANG_Y + 0.9, 0)
	root.add_child(hinge)
	if use_node_b:
		hinge.node_b = hinge.get_path_to(door)
	else:
		hinge.node_a = hinge.get_path_to(door)
	return door


func _initialize() -> void:
	door_b = _hinge_door(0.0, true)
	door_a = _hinge_door(4.0, false)

	free_body = RigidBody3D.new()
	var cs := CollisionShape3D.new()
	var box := BoxShape3D.new()
	box.size = Vector3(0.9, 1.8, 0.1)
	cs.shape = box
	free_body.add_child(cs)
	free_body.position = Vector3(8, HANG_Y, 0)
	root.add_child(free_body)


func _check(ok: bool, label: String) -> void:
	if ok:
		print("PASS: ", label)
	else:
		failures += 1
		print("FAIL: ", label)


func _process(_delta: float) -> bool:
	frames += 1
	if frames < 150:
		return false

	var fell: float = HANG_Y - free_body.global_position.y
	print("engine=%s  node_b door y=%.3f  node_a door y=%.3f  unjointed fell %.2f m"
			% [ProjectSettings.get_setting("physics/3d/physics_engine", "?"),
			door_b.global_position.y, door_a.global_position.y, fell])

	# The control has to have fallen, or gravity is off and the test proves nothing.
	_check(fell > 1.0, "control body with no joint fell freely")
	_check(absf(door_b.global_position.y - HANG_Y) < 0.35,
			"door hinged to the world by node_b is still hanging")
	_check(absf(door_a.global_position.y - HANG_Y) < 0.35,
			"door hinged to the world by node_a is still hanging")

	if failures == 0:
		print("RESULT: PASS - joints with one body are anchored to the world")
	else:
		print("RESULT: FAIL - %d world-anchored joint failures" % failures)
	quit(1 if failures > 0 else 0)
	return true
