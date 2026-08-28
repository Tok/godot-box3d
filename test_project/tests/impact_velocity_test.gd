extends SceneTree

# What speed was the body doing when it hit?
#
# Contact signals fire AFTER the solver has resolved the impact, by which point the
# velocity that mattered is already gone -- so game code reads linear_velocity during
# _physics_process and keeps the previous frame's value to describe the hit with. Impact
# sounds, damage and destruction thresholds are all scaled off that number.
#
# It is a quiet dependency: if a backend reports linear_velocity late, or reports it as
# zero for a body under an impending contact, nothing errors and nothing looks broken.
# The hit still registers, the object still bounces -- the impact is just described as
# having happened at zero speed, so every threshold keyed to it silently fails closed.
# An impact sound that never plays is exactly what that looks like.
#
# Fires a box at a wall and records the last velocity seen before contact.

var frames: int = 0
var failures: int = 0
var body: RigidBody3D
var prev_speed: float = 0.0
var speed_at_impact: float = -1.0

const THROW_SPEED: float = 12.0


func _initialize() -> void:
	var wall := StaticBody3D.new()
	wall.name = "Wall"
	var ws := CollisionShape3D.new()
	var wbox := BoxShape3D.new()
	wbox.size = Vector3(1, 10, 10)
	ws.shape = wbox
	wall.add_child(ws)
	wall.position = Vector3(6, 0, 0)
	root.add_child(wall)

	body = RigidBody3D.new()
	body.name = "Thrown"
	var cs := CollisionShape3D.new()
	var box := BoxShape3D.new()
	box.size = Vector3(0.5, 0.5, 0.5)
	cs.shape = box
	body.add_child(cs)
	body.position = Vector3(0, 0, 0)
	body.gravity_scale = 0.0
	body.contact_monitor = true
	body.max_contacts_reported = 2
	body.body_entered.connect(_on_entered)
	root.add_child(body)
	body.linear_velocity = Vector3(THROW_SPEED, 0, 0)


func _on_entered(_other: Node) -> void:
	if speed_at_impact < 0.0:
		speed_at_impact = prev_speed


func _check(ok: bool, label: String) -> void:
	if ok:
		print("PASS: ", label)
	else:
		failures += 1
		print("FAIL: ", label)


func _process(_delta: float) -> bool:
	frames += 1
	# Stand in for the game's _PhysicsProcess capture: the velocity as seen BEFORE the
	# step that resolves the impact.
	if speed_at_impact < 0.0:
		prev_speed = body.linear_velocity.length()

	if frames < 180:
		return false

	print("engine=%s  speed carried into the impact: %.3f m/s (thrown at %.1f)"
			% [ProjectSettings.get_setting("physics/3d/physics_engine", "?"),
			speed_at_impact, THROW_SPEED])
	_check(speed_at_impact >= 0.0, "the impact was seen at all")
	# The throw is unimpeded until the wall, so the speed going in should still be most
	# of the throw speed. A backend reporting zero here is the failure this test exists
	# for; the wide band is deliberate, since damping and the exact contact frame differ.
	_check(speed_at_impact > THROW_SPEED * 0.5,
			"impact speed reflects the throw, not zero")

	if failures == 0:
		print("RESULT: PASS - linear_velocity carries the impact speed")
	else:
		print("RESULT: FAIL - %d impact velocity failures" % failures)
	quit(1 if failures > 0 else 0)
	return true
