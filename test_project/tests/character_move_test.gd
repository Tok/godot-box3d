extends SceneTree

# Does a CharacterBody3D standing on a floor actually WALK?
#
# This is the one thing move_and_slide() has to do, and no contact or query test covers
# it: a character at rest is permanently touching the floor, so every physics frame asks
# body_test_motion about a cast that BEGINS in contact. Whatever the backend answers there
# is what walking feels like, and both plausible wrong answers are bad in different ways --
# a zero normal walks through the floor (loudly), a normal opposing the motion pins the
# character to the spot (silently, which is worse).
#
# The walker drives itself from _physics_process, because move_and_slide() is written for
# the physics tick: driving it from _process instead makes the distance covered depend on
# the frame rate, which in a headless run is uncapped and unrelated to the 60 Hz the
# velocity is expressed in. A first version of this test did exactly that and produced
# 1.664 m where 4.0 was expected -- a real-looking number that measured the harness.

const SPEED: float = 4.0
const SETTLE_TICKS: int = 30
const WALK_TICKS: int = 60


class Walker:
	extends CharacterBody3D

	var ticks: int = 0
	var start_x: float = 0.0
	var travelled: float = 0.0
	var ended: bool = false
	var floor_at_end: bool = false
	var y_at_end: float = 0.0

	func _physics_process(_delta: float) -> void:
		if ended:
			return
		ticks += 1
		# Settle onto the floor first, so the initial drop is not counted as walking.
		if ticks <= SETTLE_TICKS:
			velocity = Vector3(0, -1.0, 0)
			move_and_slide()
			start_x = global_position.x
			return

		velocity = Vector3(SPEED, -1.0, 0)
		move_and_slide()

		if ticks == SETTLE_TICKS + WALK_TICKS:
			travelled = global_position.x - start_x
			floor_at_end = is_on_floor()
			y_at_end = global_position.y
			ended = true


var walker: Walker
var failures: int = 0


func _initialize() -> void:
	var ground := StaticBody3D.new()
	var gs := CollisionShape3D.new()
	var gbox := BoxShape3D.new()
	gbox.size = Vector3(200, 1, 200)
	gs.shape = gbox
	ground.add_child(gs)
	ground.position = Vector3(0, -0.5, 0)
	root.add_child(ground)

	walker = Walker.new()
	var cs := CollisionShape3D.new()
	var cap := CapsuleShape3D.new()
	cap.radius = 0.4
	cap.height = 1.8
	cs.shape = cap
	walker.add_child(cs)
	walker.position = Vector3(0, 0.95, 0)
	root.add_child(walker)


func _check(ok: bool, label: String) -> void:
	if ok:
		print("PASS: ", label)
	else:
		failures += 1
		print("FAIL: ", label)


func _process(_delta: float) -> bool:
	if not walker.ended:
		return false

	var expected: float = SPEED * (float(WALK_TICKS) / 60.0)
	print("engine=%s travelled %.3f m of %.3f expected, y=%.3f, on_floor=%s"
			% [ProjectSettings.get_setting("physics/3d/physics_engine", "?"),
			walker.travelled, expected, walker.y_at_end, walker.floor_at_end])

	# Half the ideal distance is the pinned-vs-moving line; this is not a kinematics test.
	_check(walker.travelled > expected * 0.5, "character walked along the floor")
	_check(walker.floor_at_end, "character is still on the floor")
	_check(absf(walker.y_at_end - 0.9) < 0.2, "character neither sank nor climbed")

	if failures == 0:
		print("RESULT: PASS - move_and_slide walks a character across a floor")
	else:
		print("RESULT: FAIL - %d character movement failures" % failures)
	quit(1 if failures > 0 else 0)
	return true
