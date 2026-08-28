extends SceneTree

# Does a walking CharacterBody3D get STOPPED by what is in front of it?
#
# The companion to character_move_test, and the half that matters more. That one walks
# across an empty floor, so it can only catch a character that is pinned; it passes
# perfectly while the character walks through every wall in the world. Both faults live in
# the same answer -- what body_test_motion reports for a cast that begins in contact -- and
# fixing one by guessing tends to cause the other, so they have to be tested together.
#
# Walks into a static block and into a rigid one (a table is furniture, not architecture,
# and the two take different paths through the backend), and requires that the character
# ends up outside each rather than inside it.

const SPEED: float = 4.0
const SETTLE_TICKS: int = 30
const WALK_TICKS: int = 90
const WALL_X: float = 3.0
const RADIUS: float = 0.4


class Walker:
	extends CharacterBody3D

	var ticks: int = 0
	var ended: bool = false
	var x_at_end: float = 0.0
	var y_at_end: float = 0.0

	func _physics_process(_delta: float) -> void:
		if ended:
			return
		ticks += 1
		if ticks <= SETTLE_TICKS:
			velocity = Vector3(0, -1.0, 0)
			move_and_slide()
			return
		velocity = Vector3(SPEED, -1.0, 0)
		move_and_slide()
		if ticks == SETTLE_TICKS + WALK_TICKS:
			x_at_end = global_position.x
			y_at_end = global_position.y
			ended = true


var static_walker: Walker
var rigid_walker: Walker
var phased_walker: Walker
var phased_shape: CollisionShape3D
var failures: int = 0


func _floor_at(z: float) -> void:
	var ground := StaticBody3D.new()
	var gs := CollisionShape3D.new()
	var gbox := BoxShape3D.new()
	gbox.size = Vector3(200, 1, 8)
	gs.shape = gbox
	ground.add_child(gs)
	ground.position = Vector3(0, -0.5, z)
	root.add_child(ground)


func _walker_at(z: float) -> Walker:
	var w := Walker.new()
	var cs := CollisionShape3D.new()
	var cap := CapsuleShape3D.new()
	cap.radius = RADIUS
	cap.height = 1.8
	cs.shape = cap
	w.add_child(cs)
	w.position = Vector3(0, 0.95, z)
	root.add_child(w)
	return w


func _initialize() -> void:
	# Lane 1: a static block, i.e. architecture.
	_floor_at(0.0)
	var wall := StaticBody3D.new()
	var ws := CollisionShape3D.new()
	var wbox := BoxShape3D.new()
	wbox.size = Vector3(1, 3, 6)
	ws.shape = wbox
	wall.add_child(ws)
	wall.position = Vector3(WALL_X, 1.5, 0)
	root.add_child(wall)
	static_walker = _walker_at(0.0)

	# Lane 2: a heavy rigid block, i.e. a table. Frozen so the test is about the
	# character being stopped, not about how far it shoves the furniture.
	_floor_at(20.0)
	var table := RigidBody3D.new()
	table.freeze = true
	var ts := CollisionShape3D.new()
	var tbox := BoxShape3D.new()
	tbox.size = Vector3(1, 3, 6)
	ts.shape = tbox
	table.add_child(ts)
	table.position = Vector3(WALL_X, 1.5, 20)
	root.add_child(table)
	rigid_walker = _walker_at(20.0)

	# Lane 3: the same static block, but the walker's collider is DISABLED. Turning a
	# collider off is how a game says "pass through this" — a noclip mode, a ghost, a
	# phase dash — and a motion query that ignores `disabled` makes all of them solid
	# while the same body stays invisible to every ray, area and contact.
	_floor_at(40.0)
	var wall3 := StaticBody3D.new()
	var w3s := CollisionShape3D.new()
	var w3box := BoxShape3D.new()
	w3box.size = Vector3(1, 3, 6)
	w3s.shape = w3box
	wall3.add_child(w3s)
	wall3.position = Vector3(WALL_X, 1.5, 40)
	root.add_child(wall3)
	phased_walker = _walker_at(40.0)
	phased_shape = phased_walker.get_child(0)
	phased_shape.disabled = true


func _check(ok: bool, label: String) -> void:
	if ok:
		print("PASS: ", label)
	else:
		failures += 1
		print("FAIL: ", label)


func _process(_delta: float) -> bool:
	if not (static_walker.ended and rigid_walker.ended and phased_walker.ended):
		return false

	# The block spans x in [2.5, 3.5]; a capsule of radius 0.4 stopped against its near
	# face sits at x = 2.1. Anything past the near face is inside the block.
	var limit: float = WALL_X - 0.5
	print("engine=%s  static lane x=%.3f  rigid lane x=%.3f  (block face at %.2f)"
			% [ProjectSettings.get_setting("physics/3d/physics_engine", "?"),
			static_walker.x_at_end, rigid_walker.x_at_end, limit])

	_check(static_walker.x_at_end < limit, "character stopped at the static block")
	_check(rigid_walker.x_at_end < limit, "character stopped at the frozen rigid block")
	# It must have actually walked up to the thing, or "stopped" is just "never moved"
	# and this test would pass on a pinned character.
	_check(static_walker.x_at_end > 1.0, "character reached the static block")
	_check(rigid_walker.x_at_end > 1.0, "character reached the rigid block")
	print("phased lane x=%.3f" % phased_walker.x_at_end)
	_check(phased_walker.x_at_end > WALL_X + 1.0,
			"character with a DISABLED collider passed through the block")

	if failures == 0:
		print("RESULT: PASS - a walking character is stopped by what is in front of it")
	else:
		print("RESULT: FAIL - %d blocking failures" % failures)
	quit(1 if failures > 0 else 0)
	return true
