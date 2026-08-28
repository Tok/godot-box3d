extends SceneTree

# Does contact monitoring fire the SIGNALS, not just fill the contact list?
#
# These are two different things and only one of them was covered. A backend can report
# perfect contact points, normals and impulses through PhysicsDirectBodyState3D and still
# never emit body_entered, because RigidBody3D builds that signal by diffing the reported
# contacts frame to frame -- keyed on the collider AND the shape indices. Game code
# overwhelmingly listens to the signal rather than polling the state, so this is the path
# that decides whether an impact does anything: a sound, a dent, a smash.
#
# Drops a body onto a floor and requires body_entered, body_shape_entered, and then
# body_exited once it is taken away again.

var frames: int = 0
var failures: int = 0
var body: RigidBody3D
var ground: StaticBody3D

var entered: Array[String] = []
var shape_entered_count: int = 0
var exited: Array[String] = []


func _initialize() -> void:
	ground = StaticBody3D.new()
	ground.name = "Ground"
	var gs := CollisionShape3D.new()
	var gbox := BoxShape3D.new()
	gbox.size = Vector3(20, 1, 20)
	gs.shape = gbox
	ground.add_child(gs)
	ground.position = Vector3(0, -0.5, 0)
	root.add_child(ground)

	body = RigidBody3D.new()
	body.name = "Faller"
	var cs := CollisionShape3D.new()
	var box := BoxShape3D.new()
	box.size = Vector3(0.6, 0.6, 0.6)
	cs.shape = box
	body.add_child(cs)
	body.position = Vector3(0, 3, 0)
	# What FurniturePiece does: monitoring on, a small contact budget, one listener.
	body.contact_monitor = true
	body.max_contacts_reported = 2
	body.body_entered.connect(_on_entered)
	body.body_exited.connect(_on_exited)
	body.body_shape_entered.connect(_on_shape_entered)
	root.add_child(body)


func _on_entered(other: Node) -> void:
	entered.append(String(other.name))


func _on_exited(other: Node) -> void:
	exited.append(String(other.name))


func _on_shape_entered(_rid: RID, _other: Node, _other_shape: int, _local_shape: int) -> void:
	shape_entered_count += 1


func _check(ok: bool, label: String) -> void:
	if ok:
		print("PASS: ", label)
	else:
		failures += 1
		print("FAIL: ", label)


func _process(_delta: float) -> bool:
	frames += 1

	# Landed and settled by here.
	if frames == 120:
		print("entered: ", entered, "  body_shape_entered: ", shape_entered_count)
		_check(entered.has("Ground"), "body_entered fired for the floor it landed on")
		_check(shape_entered_count > 0, "body_shape_entered fired too")
		# Take the floor away; the pair must be reported as gone.
		ground.queue_free()
		return false

	if frames == 200:
		print("exited: ", exited)
		_check(exited.has("Ground"), "body_exited fired when the floor was removed")
		if failures == 0:
			print("RESULT: PASS - contact monitoring emits the entered/exited signals")
		else:
			print("RESULT: FAIL - %d contact signal failures" % failures)
		quit(1 if failures > 0 else 0)
		return true

	return false
