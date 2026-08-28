#include "box3d_physics_direct_space_state_3d.hpp"

#include "../misc/box3d_shape_proxy.hpp"
#include "../misc/type_conversions.hpp"
#include "../objects/box3d_area_impl_3d.hpp"
#include "../objects/box3d_body_impl_3d.hpp"
#include "../objects/box3d_shaped_object_impl_3d.hpp"
#include "../servers/box3d_physics_server_3d.hpp"
#include "../shapes/box3d_shape_impl_3d.hpp"
#include "box3d_query_filter_3d.hpp"
#include "box3d_space_3d.hpp"

#include <box3d/box3d.h>

namespace {

struct OverlapContext {
	const Box3DQueryFilter3D* filter = nullptr;
	PhysicsServer3DExtensionShapeResult* results = nullptr;
	int32_t max_results = 0;
	int32_t count = 0;
};

bool should_report(void* p_user_data, const Box3DQueryFilter3D& p_filter, Box3DShapedObjectImpl3D*& r_object) {
	auto* object = static_cast<Box3DShapedObjectImpl3D*>(p_user_data);
	if (object == nullptr) {
		return false;
	}
	const bool is_area = dynamic_cast<Box3DAreaImpl3D*>(object) != nullptr;
	if (is_area && !p_filter.collide_with_areas) {
		return false;
	}
	if (!is_area && !p_filter.collide_with_bodies) {
		return false;
	}
	if (p_filter.should_exclude(object->get_rid())) {
		return false;
	}
	r_object = object;
	return true;
}

bool overlap_result_fcn(b3ShapeId p_shape_id, void* p_context) {
	auto* ctx = static_cast<OverlapContext*>(p_context);
	if (ctx->count >= ctx->max_results) {
		return false;
	}

	const b3BodyId body_id = b3Shape_GetBody(p_shape_id);
	Box3DShapedObjectImpl3D* object = nullptr;
	if (!should_report(b3Body_GetUserData(body_id), *ctx->filter, object)) {
		return true;
	}

	PhysicsServer3DExtensionShapeResult& result = ctx->results[ctx->count];
	result.rid = object->get_rid();
	result.collider_id = object->get_instance_id();
	// THE POINTER, NOT JUST THE ID. Godot builds the result dictionary a caller sees from
	// this field directly -- `d["collider"] = result.collider` -- and does NOT resolve it
	// from collider_id. Leave it and every query answers with a null collider while
	// position, normal, rid and collider_id are all perfectly correct, so the query looks
	// like it worked. See _intersect_ray for what that costs.
	result.collider = engine_object_from_id(object->get_instance_id());
	result.shape = b3_get_shape_index(p_shape_id);
	ctx->count++;
	return true;
}

struct CollideShapeContext {
	const Box3DQueryFilter3D* filter = nullptr;
	const b3ShapeProxy* query_proxy = nullptr;
	Vector3* results = nullptr;
	int32_t max_results = 0;
	int32_t count = 0;
};

// Reports the closest points between the query shape and one overlapping shape. Godot wants
// world-space pairs, and b3ShapeDistance runs in frame A, which is world space here because
// Box3DShapeProxy3D already bakes the transform into its points.
bool collide_shape_result_fcn(b3ShapeId p_shape_id, void* p_context) {
	auto* ctx = static_cast<CollideShapeContext*>(p_context);
	if (ctx->count >= ctx->max_results) {
		return false;
	}

	const b3BodyId body_id = b3Shape_GetBody(p_shape_id);
	Box3DShapedObjectImpl3D* object = nullptr;
	if (!should_report(b3Body_GetUserData(body_id), *ctx->filter, object)) {
		return true;
	}

	const Transform3D object_transform = object->get_transform();
	for (int32_t i = 0; i < object->get_shape_count(); i++) {
		if (!object->has_shape_id(i) || !B3_ID_EQUALS(object->get_shape_id(i), p_shape_id)) {
			continue;
		}

		const Box3DShapeProxy3D other_proxy(object->get_shape(i), object_transform * object->get_shape_transform(i));
		if (!other_proxy.is_supported()) {
			return true;
		}

		b3DistanceInput input{};
		input.proxyA = *ctx->query_proxy;
		input.proxyB = other_proxy.get_proxy();
		input.transform = b3Transform_identity;
		input.useRadii = true;

		b3SimplexCache cache{};
		const b3DistanceOutput output = b3ShapeDistance(&input, &cache, nullptr, 0);

		// GJK cannot recover penetration depth, so an overlapping pair reports its witness
		// point for both sides rather than a fabricated depth.
		ctx->results[ctx->count * 2 + 0] = b3_to_godot(output.pointA);
		ctx->results[ctx->count * 2 + 1] = b3_to_godot(output.pointB);
		ctx->count++;
		return true;
	}
	return true;
}

struct RayContext {
	const Box3DQueryFilter3D* filter = nullptr;
	bool hit_from_inside = false;
	bool has_hit = false;
	// Keep searching past a hit the cast already begins touching. Only character motion
	// wants this -- see _body_test_motion.
	bool skip_initial_contact = false;
	b3ShapeId shape_id = b3_nullShapeId;
	b3Pos point{};
	b3Vec3 normal{};
	float fraction = 1.0f;
};

float cast_result_fcn(b3ShapeId p_shape_id, b3Pos p_point, b3Vec3 p_normal, float p_fraction, uint64_t, int, int, void* p_context) {
	auto* ctx = static_cast<RayContext*>(p_context);

	const b3BodyId body_id = b3Shape_GetBody(p_shape_id);
	Box3DShapedObjectImpl3D* object = nullptr;
	if (!should_report(b3Body_GetUserData(body_id), *ctx->filter, object)) {
		return -1.0f;
	}

	// A hit the cast BEGINS touching comes back as fraction 0 with a zero normal: there is
	// no time of impact to take a normal at. Such a hit cannot be described to a caller
	// that needs a surface direction, and worse, taking it ENDS the cast at zero -- so
	// everything genuinely in the way further along is never seen. Returning -1 drops this
	// shape and lets the cast carry on; returning the fraction would stop here.
	if (ctx->skip_initial_contact && p_fraction <= 0.0f && !b3_to_godot(p_normal).is_normalized()) {
		return -1.0f;
	}

	ctx->has_hit = true;
	ctx->shape_id = p_shape_id;
	ctx->point = p_point;
	ctx->normal = p_normal;
	ctx->fraction = p_fraction;
	return p_fraction;
}

} // namespace

bool Box3DPhysicsDirectSpaceState3D::_intersect_ray(
		const Vector3& p_from,
		const Vector3& p_to,
		uint32_t p_collision_mask,
		bool p_collide_with_bodies,
		bool p_collide_with_areas,
		bool p_hit_from_inside,
		bool p_hit_back_faces,
		bool p_pick_ray,
		PhysicsServer3DExtensionRayResult* p_result) {
	ERR_FAIL_NULL_V(space, false);

	Box3DQueryFilter3D filter(p_collision_mask, p_collide_with_bodies, p_collide_with_areas);
	filter.direct_state = this;

	RayContext context;
	context.filter = &filter;
	context.hit_from_inside = p_hit_from_inside;

	const b3Vec3 origin = godot_to_b3(p_from);
	const b3Vec3 translation = godot_to_b3(p_to - p_from);

	b3World_CastRay(space->get_world_id(), origin, translation, filter.filter, cast_result_fcn, &context);

	if (!context.has_hit) {
		return false;
	}

	const b3BodyId body_id = b3Shape_GetBody(context.shape_id);
	auto* object = static_cast<Box3DShapedObjectImpl3D*>(b3Body_GetUserData(body_id));
	if (object == nullptr) {
		return false;
	}

	p_result->position = b3_to_godot(context.point);
	p_result->normal = b3_to_godot(context.normal);
	p_result->rid = object->get_rid();
	p_result->collider_id = object->get_instance_id();
	// GODOT READS THE POINTER, NOT THE ID. PhysicsDirectSpaceState3D builds the dictionary
	// a caller actually sees with `d["collider"] = inters.collider`, straight from this
	// field; it never resolves collider_id itself. Every other backend fills it, so it
	// reads as part of the struct rather than as work -- and leaving it null does not
	// error, does not warn, and does not disturb position, normal, rid, shape or
	// collider_id, all of which stay correct.
	//
	// So every ray in the game answers "I hit something, at exactly here, and it is
	// nothing." Any code shaped like `if (hit["collider"] is Door d)` silently matches
	// nothing, which is a game where the action key stops working and no log says why.
	p_result->collider = engine_object_from_id(object->get_instance_id());
	p_result->shape = b3_get_shape_index(context.shape_id);
	return true;
}

int32_t Box3DPhysicsDirectSpaceState3D::_intersect_point(
		const Vector3& p_position,
		uint32_t p_collision_mask,
		bool p_collide_with_bodies,
		bool p_collide_with_areas,
		PhysicsServer3DExtensionShapeResult* p_results,
		int32_t p_max_results) {
	ERR_FAIL_NULL_V(space, 0);

	Box3DQueryFilter3D filter(p_collision_mask, p_collide_with_bodies, p_collide_with_areas);
	filter.direct_state = this;

	const b3Vec3 point = godot_to_b3(p_position);
	b3ShapeProxy proxy;
	proxy.points = &point;
	proxy.count = 1;
	proxy.radius = 0.0f;

	OverlapContext context;
	context.filter = &filter;
	context.results = p_results;
	context.max_results = p_max_results;

	b3World_OverlapShape(space->get_world_id(), b3Vec3_zero, &proxy, filter.filter, overlap_result_fcn, &context);

	return context.count;
}

int32_t Box3DPhysicsDirectSpaceState3D::_intersect_shape(
		const RID& p_shape_rid,
		const Transform3D& p_transform,
		const Vector3& p_motion,
		double p_margin,
		uint32_t p_collision_mask,
		bool p_collide_with_bodies,
		bool p_collide_with_areas,
		PhysicsServer3DExtensionShapeResult* p_results,
		int32_t p_max_results) {
	ERR_FAIL_NULL_V(space, 0);

	Box3DShapeImpl3D* shape = Box3DPhysicsServer3D::get_singleton()->get_shape(p_shape_rid);
	ERR_FAIL_NULL_V(shape, 0);

	const Box3DShapeProxy3D shape_proxy(shape, p_transform);
	if (!shape_proxy.is_supported()) {
		return 0;
	}

	Box3DQueryFilter3D filter(p_collision_mask, p_collide_with_bodies, p_collide_with_areas);
	filter.direct_state = this;

	OverlapContext context;
	context.filter = &filter;
	context.results = p_results;
	context.max_results = p_max_results;

	b3World_OverlapShape(space->get_world_id(), b3Vec3_zero, &shape_proxy.get_proxy(), filter.filter, overlap_result_fcn, &context);

	return context.count;
}

bool Box3DPhysicsDirectSpaceState3D::_cast_motion(
		const RID& p_shape_rid,
		const Transform3D& p_transform,
		const Vector3& p_motion,
		double p_margin,
		uint32_t p_collision_mask,
		bool p_collide_with_bodies,
		bool p_collide_with_areas,
		float* p_closest_safe,
		float* p_closest_unsafe,
		PhysicsServer3DExtensionShapeRestInfo* p_info) {
	ERR_FAIL_NULL_V(space, false);

	Box3DShapeImpl3D* shape = Box3DPhysicsServer3D::get_singleton()->get_shape(p_shape_rid);
	ERR_FAIL_NULL_V(shape, false);

	const Box3DShapeProxy3D shape_proxy(shape, p_transform);
	if (!shape_proxy.is_supported()) {
		*p_closest_safe = 1.0;
		*p_closest_unsafe = 1.0;
		return false;
	}

	Box3DQueryFilter3D filter(p_collision_mask, p_collide_with_bodies, p_collide_with_areas);
	filter.direct_state = this;

	RayContext context;
	context.filter = &filter;

	b3World_CastShape(space->get_world_id(), b3Vec3_zero, &shape_proxy.get_proxy(), godot_to_b3(p_motion), filter.filter, cast_result_fcn, &context);

	if (!context.has_hit) {
		*p_closest_safe = 1.0;
		*p_closest_unsafe = 1.0;
		return false;
	}

	*p_closest_safe = context.fraction;
	*p_closest_unsafe = context.fraction;
	return true;
}

bool Box3DPhysicsDirectSpaceState3D::_collide_shape(
		const RID& p_shape_rid,
		const Transform3D& p_transform,
		const Vector3& p_motion,
		double p_margin,
		uint32_t p_collision_mask,
		bool p_collide_with_bodies,
		bool p_collide_with_areas,
		void* p_results,
		int32_t p_max_results,
		int32_t* p_result_count) {
	*p_result_count = 0;
	ERR_FAIL_NULL_V(space, false);
	if (p_max_results <= 0) {
		return false;
	}

	Box3DShapeImpl3D* shape = Box3DPhysicsServer3D::get_singleton()->get_shape(p_shape_rid);
	ERR_FAIL_NULL_V(shape, false);

	const Box3DShapeProxy3D shape_proxy(shape, p_transform);
	if (!shape_proxy.is_supported()) {
		return false;
	}

	Box3DQueryFilter3D filter(p_collision_mask, p_collide_with_bodies, p_collide_with_areas);
	filter.direct_state = this;

	CollideShapeContext context;
	context.filter = &filter;
	context.query_proxy = &shape_proxy.get_proxy();
	context.results = static_cast<Vector3*>(p_results);
	context.max_results = p_max_results;

	b3World_OverlapShape(
			space->get_world_id(), b3Vec3_zero, &shape_proxy.get_proxy(), filter.filter, collide_shape_result_fcn, &context);

	*p_result_count = context.count;
	return context.count > 0;
}

bool Box3DPhysicsDirectSpaceState3D::_rest_info(
		const RID& p_shape_rid,
		const Transform3D& p_transform,
		const Vector3& p_motion,
		double p_margin,
		uint32_t p_collision_mask,
		bool p_collide_with_bodies,
		bool p_collide_with_areas,
		PhysicsServer3DExtensionShapeRestInfo* p_info) {
	ERR_FAIL_NULL_V(space, false);

	Box3DShapeImpl3D* shape = Box3DPhysicsServer3D::get_singleton()->get_shape(p_shape_rid);
	ERR_FAIL_NULL_V(shape, false);

	const Box3DShapeProxy3D shape_proxy(shape, p_transform);
	if (!shape_proxy.is_supported()) {
		return false;
	}

	Box3DQueryFilter3D filter(p_collision_mask, p_collide_with_bodies, p_collide_with_areas);
	filter.direct_state = this;

	RayContext context;
	context.filter = &filter;

	b3World_CastShape(space->get_world_id(), b3Vec3_zero, &shape_proxy.get_proxy(), godot_to_b3(p_motion), filter.filter, cast_result_fcn, &context);

	if (!context.has_hit) {
		return false;
	}

	const b3BodyId body_id = b3Shape_GetBody(context.shape_id);
	auto* object = static_cast<Box3DShapedObjectImpl3D*>(b3Body_GetUserData(body_id));
	if (object == nullptr) {
		return false;
	}

	p_info->point = b3_to_godot(context.point);
	p_info->normal = b3_to_godot(context.normal);
	p_info->rid = object->get_rid();
	p_info->collider_id = object->get_instance_id();
	p_info->shape = b3_get_shape_index(context.shape_id);

	auto* body = dynamic_cast<Box3DBodyImpl3D*>(object);
	if (body != nullptr) {
		p_info->linear_velocity = body->get_linear_velocity();
	}

	return true;
}

Vector3 Box3DPhysicsDirectSpaceState3D::_get_closest_point_to_object_volume(const RID& p_object, const Vector3& p_point) const {
	Box3DShapedObjectImpl3D* object = Box3DPhysicsServer3D::get_singleton()->get_body(p_object);
	if (object == nullptr) {
		object = Box3DPhysicsServer3D::get_singleton()->get_area(p_object);
	}
	if (object == nullptr || !object->has_body_id()) {
		return p_point;
	}

	b3Vec3 result_point{};
	b3Body_GetClosestPoint(object->get_body_id(), &result_point, godot_to_b3(p_point));
	return b3_to_godot(result_point);
}

bool Box3DPhysicsDirectSpaceState3D::test_body_motion(
		Box3DShapedObjectImpl3D& p_body,
		const Transform3D& p_transform,
		const Vector3& p_motion,
		double p_margin,
		int32_t p_max_collisions,
		bool p_recovery_as_collision,
		PhysicsServer3DExtensionMotionResult* p_result) const {
	ERR_FAIL_NULL_V(space, false);

	p_result->travel = Vector3();
	p_result->remainder = p_motion;
	p_result->collision_depth = 0.0f;
	p_result->collision_safe_fraction = 1.0f;
	p_result->collision_unsafe_fraction = 1.0f;
	p_result->collision_count = 0;

	// A DISABLED SHAPE IS NOT A SHAPE. Everywhere else in the backend honours that -- a
	// disabled instance has no b3Shape in the world at all -- but this query builds its
	// own proxy from the body's shape list rather than from the world, so it has to check.
	//
	// Taking shape 0 unconditionally means a CharacterBody3D whose collider was disabled
	// still collides with everything, while the same body is invisible to every ray, area
	// and contact in the game. Turning a collider off is how a game says "pass through
	// this" -- a noclip mode, a ghost, a dash -- and none of it works.
	int32_t motion_shape = -1;
	for (int32_t i = 0; i < p_body.get_shape_count(); i++) {
		if (!p_body.is_shape_disabled(i) && p_body.get_shape(i) != nullptr) {
			motion_shape = i;
			break;
		}
	}
	if (motion_shape < 0) {
		// Nothing solid left: the whole motion is unobstructed, which is the point.
		p_result->travel = p_motion;
		p_result->remainder = Vector3();
		return false;
	}

	Box3DShapeImpl3D* first_shape = p_body.get_shape(motion_shape);

	Box3DQueryFilter3D filter;
	filter.set_collision_mask(p_body.get_collision_mask());
	filter.exclude.insert(p_body.get_rid());

	const Box3DShapeProxy3D shape_proxy(first_shape, p_transform * p_body.get_shape_transform(motion_shape));
	if (!shape_proxy.is_supported()) {
		p_result->travel = p_motion;
		p_result->remainder = Vector3();
		return false;
	}

	// A CHARACTER IS ALWAYS TOUCHING ITS FLOOR, AND THAT COSTS TWO SEPARATE FIXES.
	//
	// Every frame's motion cast therefore begins in contact, and a cast that begins in
	// contact has no time of impact -- Box3D answers fraction 0 with a zero normal. Both
	// obvious ways to handle that one degenerate answer are wrong: pass it through and
	// slide() errors and ignores the surface; invent a normal opposing the motion and
	// slide() cancels the motion to exactly zero, pinning the character silently.
	//
	// move_and_slide issues SEVERAL casts per frame, and they fail differently, which is
	// why one fix is not enough:
	//
	//   1. the cast carrying gravity, motion (vx, -vy, 0). BACKING THE CAST OFF fixes
	//      this one: start it a hair behind the motion and the floor becomes an ordinary
	//      hit at a small positive fraction with its real normal (measured: fraction
	//      0.127, normal +Y, where it was 0 and zero).
	//   2. the SLID REMAINDER, motion (vx, 0, 0), purely horizontal. Backing off along
	//      the motion moves the capsule sideways and cannot lift it off the floor, so
	//      this one still begins in contact -- and taking that hit ends the cast at
	//      fraction 0, so the wall two centimetres ahead is never seen. The character
	//      walks through everything. SKIPPING degenerate hits (skip_initial_contact,
	//      above) is what fixes this one.
	//
	// Each fix alone produces a different, plausible-looking bug: back-off alone walks
	// through walls, skip alone falls through floors. Both are needed, and a test for
	// each -- character_move_test and character_blocked_test.
	//
	// The proxy's points are relative to the cast origin, so moving the origin moves the
	// whole shape. Fractions then come back along the LENGTHENED path and have to be
	// remapped onto the caller's motion, or every travel/remainder is off by the back-off.
	const real_t motion_length = p_motion.length();
	const Vector3 back_off_dir = motion_length > 0.0f ? p_motion / motion_length : Vector3();
	const real_t back_off = MAX((real_t)p_margin, (real_t)0.01);

	RayContext context;
	context.filter = &filter;
	context.skip_initial_contact = true;

	b3World_CastShape(
			space->get_world_id(),
			godot_to_b3(-back_off_dir * back_off),
			&shape_proxy.get_proxy(),
			godot_to_b3(p_motion + back_off_dir * back_off),
			filter.filter,
			cast_result_fcn,
			&context);

	if (!context.has_hit) {
		p_result->travel = p_motion;
		p_result->remainder = Vector3();
		return false;
	}

	// Remap: the hit sits at context.fraction along (motion + back_off), measured from
	// back_off behind the caller's start.
	if (motion_length > 0.0f) {
		const real_t travelled = context.fraction * (motion_length + back_off) - back_off;
		context.fraction = (float)CLAMP(travelled / motion_length, (real_t)0.0, (real_t)1.0);
	} else {
		context.fraction = 0.0f;
	}

	// GODOT REQUIRES A UNIT NORMAL HERE AND DOES NOT CHECK. move_and_slide() feeds this
	// straight to Vector3::slide(), and there is no safe way to be vague about it:
	//
	//   - a ZERO normal makes slide() print "must be normalized" every frame and return
	//     the motion unchanged, so the character walks through what it is touching;
	//   - a normal OPPOSING the motion (the obvious guess for "something is in the way")
	//     makes slide() cancel the motion to exactly zero, and the character is pinned to
	//     the spot holding a direction key, silently. That is worse, because nothing is
	//     printed and the fault looks like broken input.
	//
	// So the normal is never invented. The cast above refuses hits it cannot describe
	// (skip_initial_contact) and carries on to one it can, which is what makes standing
	// on a floor -- a permanent zero-fraction contact -- not read as an obstruction. If a
	// reported hit still has no usable normal, report NO collision rather than a wrong
	// one, and note that returning true with collision_count == 0 is not a way to say
	// that: Godot reads collisions[0] and trips an out-of-bounds error.
	const Vector3 normal = b3_to_godot(context.normal);
	if (!normal.is_normalized()) {
		p_result->travel = p_motion;
		p_result->remainder = Vector3();
		return false;
	}

	p_result->travel = p_motion * context.fraction;
	p_result->remainder = p_motion * (1.0f - context.fraction);
	p_result->collision_safe_fraction = context.fraction;
	p_result->collision_unsafe_fraction = context.fraction;

	const b3BodyId body_id = b3Shape_GetBody(context.shape_id);
	auto* other = static_cast<Box3DShapedObjectImpl3D*>(b3Body_GetUserData(body_id));
	if (other != nullptr && p_max_collisions > 0) {
		PhysicsServer3DExtensionMotionCollision& collision = p_result->collisions[0];
		collision.position = b3_to_godot(context.point);
		collision.normal = normal;
		collision.collider = other->get_rid();
		collision.collider_id = other->get_instance_id();
		collision.collider_shape = b3_get_shape_index(context.shape_id);
		collision.depth = 0.0f;
		p_result->collision_count = 1;
	}

	return true;
}
