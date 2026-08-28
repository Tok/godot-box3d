extends SceneTree

# WHICH shape of a multi-shape body did I hit?
#
# Godot addresses a body's shapes by index, and a body that carries many shapes is the
# only case where the answer is interesting -- so it is also the only case where getting
# it wrong is invisible. A backend that always answers 0 still returns the right body,
# the right position and the right normal; every query looks like it worked. What breaks
# is anything that keyed something to a PART of a body: a wall panel per shape, a
# destructible section, per-surface materials.
#
# Covers the three places an index is reported: intersect_ray, intersect_point (the
# overlap path, which several other queries share), and get_rest_info. Then removes a
# shape and re-tests, because the indices renumber and the live b3Shapes have to be
# renumbered with them -- a body that has ever lost a shape is where a stale index shows
# up, long after the code that removed it ran.

var frames: int = 0
var failures: int = 0
var body: StaticBody3D
var shapes: Array[CollisionShape3D] = []

# Three separated boxes in a row, so a ray down each x lands on exactly one of them and
# the expected index is unambiguous.
const XS: Array[float] = [-4.0, 0.0, 4.0]


func _initialize() -> void:
	body = StaticBody3D.new()
	for x in XS:
		var cs: CollisionShape3D = CollisionShape3D.new()
		var box: BoxShape3D = BoxShape3D.new()
		box.size = Vector3(2, 1, 2)
		cs.shape = box
		cs.position = Vector3(x, 0, 0)
		body.add_child(cs)
		shapes.append(cs)
	root.add_child(body)


func _expect(label: String, got: int, want: int) -> void:
	if got == want:
		print("PASS: %s -> shape %d" % [label, got])
	else:
		failures += 1
		print("FAIL: %s -> shape %d, expected %d" % [label, got, want])


func _ray_shape(x: float) -> int:
	var ss: PhysicsDirectSpaceState3D = get_root().get_world_3d().direct_space_state
	var q := PhysicsRayQueryParameters3D.create(Vector3(x, 5, 0), Vector3(x, -5, 0))
	var hit: Dictionary = ss.intersect_ray(q)
	# WHICH OBJECT, not just where. Godot fills d["collider"] from a POINTER field the
	# backend has to set; a backend that sets only collider_id returns a hit whose
	# position, normal, rid and collider_id are all correct and whose collider is null.
	# Nothing errors, and every `if hit.collider is Door` in a game quietly matches
	# nothing. Asserted here because a shape index is useless without the body it
	# indexes into.
	if hit.get("collider") != body:
		failures += 1
		print("FAIL: ray at x=%.1f returned collider %s, expected the body" % [x, hit.get("collider")])
	if not hit.has("shape"):
		failures += 1
		print("FAIL: ray at x=%.1f hit nothing" % x)
		return -1
	return int(hit["shape"])


func _point_shape(x: float) -> int:
	var ss: PhysicsDirectSpaceState3D = get_root().get_world_3d().direct_space_state
	var q := PhysicsPointQueryParameters3D.new()
	q.position = Vector3(x, 0, 0)
	var hits: Array[Dictionary] = ss.intersect_point(q, 8)
	if hits.is_empty():
		failures += 1
		print("FAIL: point at x=%.1f hit nothing" % x)
		return -1
	return int(hits[0]["shape"])


func _rest_shape(x: float) -> int:
	var ss: PhysicsDirectSpaceState3D = get_root().get_world_3d().direct_space_state
	var q := PhysicsShapeQueryParameters3D.new()
	var probe := SphereShape3D.new()
	probe.radius = 0.4
	q.shape = probe
	q.transform = Transform3D(Basis(), Vector3(x, 0.6, 0))
	q.motion = Vector3(0, -2, 0)
	var info: Dictionary = ss.get_rest_info(q)
	if not info.has("shape"):
		failures += 1
		print("FAIL: rest_info at x=%.1f found nothing" % x)
		return -1
	return int(info["shape"])


func _process(_delta: float) -> bool:
	frames += 1
	if frames != 5:
		return false

	for i in XS.size():
		_expect("ray at x=%.1f" % XS[i], _ray_shape(XS[i]), i)
	for i in XS.size():
		_expect("point at x=%.1f" % XS[i], _point_shape(XS[i]), i)
	for i in XS.size():
		_expect("rest_info at x=%.1f" % XS[i], _rest_shape(XS[i]), i)

	# Drop the middle shape. The last one is now index 1, and the b3Shape behind it has
	# to have been renumbered too -- this is the half a caller never thinks about.
	shapes[1].queue_free()
	body.remove_child(shapes[1])
	_expect("after removal, ray at x=%.1f" % XS[0], _ray_shape(XS[0]), 0)
	_expect("after removal, ray at x=%.1f" % XS[2], _ray_shape(XS[2]), 1)

	if failures == 0:
		print("RESULT: PASS - multi-shape bodies report the shape that was actually hit")
	else:
		print("RESULT: FAIL - %d shape index mismatches" % failures)
	quit(1 if failures > 0 else 0)
	return true
