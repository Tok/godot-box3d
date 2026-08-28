extends SceneTree

# Does an AnimatableBody3D with sync_to_physics actually GO where it is put?
#
# This is the node for a moving platform, a lift, a powered door -- anything a game slides
# around by script that still has to shove physics out of the way. With sync_to_physics
# on, the node treats the PHYSICS STATE as the truth: it records the last transform the
# server reported and, on any direct transform change, sets itself back to it. The server
# is expected to report the new one through the state-sync callback.
#
# A backend that raises that callback only from its solver's own move events never raises
# it for a body moved from outside, so the callback never runs, the recorded transform
# stays stale, and the node is reverted every frame. The COLLIDER moves and the VISUAL
# does not -- which in a game is a door you can walk through that still looks shut, and
# reads as a rendering bug rather than a physics one.
#
# Asserts the node ends where it was put, and that a body in front of it is actually
# pushed, since a platform that reports its position but does not sweep is the other half.

var frames: int = 0
var failures: int = 0
var platform: AnimatableBody3D
var rider: RigidBody3D

const TRAVEL: float = 4.0
const MOVE_FRAMES: int = 60


func _initialize() -> void:
	var ground := StaticBody3D.new()
	var gs := CollisionShape3D.new()
	var gbox := BoxShape3D.new()
	gbox.size = Vector3(40, 1, 40)
	gs.shape = gbox
	ground.add_child(gs)
	ground.position = Vector3(0, -0.5, 0)
	root.add_child(ground)

	platform = AnimatableBody3D.new()
	platform.sync_to_physics = true
	var ps := CollisionShape3D.new()
	var pbox := BoxShape3D.new()
	pbox.size = Vector3(1, 2, 4)
	ps.shape = pbox
	platform.add_child(ps)
	platform.position = Vector3(0, 1, 0)
	root.add_child(platform)

	# Something for it to shove, sat in its path.
	rider = RigidBody3D.new()
	var rs := CollisionShape3D.new()
	var rbox := BoxShape3D.new()
	rbox.size = Vector3(0.6, 0.6, 0.6)
	rs.shape = rbox
	rider.add_child(rs)
	rider.position = Vector3(2.0, 0.3, 0)
	root.add_child(rider)


func _check(ok: bool, label: String) -> void:
	if ok:
		print("PASS: ", label)
	else:
		failures += 1
		print("FAIL: ", label)


func _process(_delta: float) -> bool:
	frames += 1
	if frames <= MOVE_FRAMES:
		# Drive it the way a game does: set the transform, every physics tick.
		platform.position = Vector3(TRAVEL * (float(frames) / MOVE_FRAMES), 1, 0)
		return false

	if frames < MOVE_FRAMES + 30:
		return false

	print("engine=%s  platform x=%.3f of %.1f asked  rider x=%.3f"
			% [ProjectSettings.get_setting("physics/3d/physics_engine", "?"),
			platform.global_position.x, TRAVEL, rider.global_position.x])

	_check(absf(platform.global_position.x - TRAVEL) < 0.2,
			"platform ended where it was put (visual follows the body)")
	_check(rider.global_position.x > 2.3, "platform pushed the body in its path")

	if failures == 0:
		print("RESULT: PASS - sync_to_physics platforms move and sweep")
	else:
		print("RESULT: FAIL - %d animatable sync failures" % failures)
	quit(1 if failures > 0 else 0)
	return true
