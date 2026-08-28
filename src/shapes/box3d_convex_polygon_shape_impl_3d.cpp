#include "box3d_convex_polygon_shape_impl_3d.hpp"

#include "../misc/box3d_globals.hpp"
#include "../misc/type_conversions.hpp"

#include <box3d/collision.h>

Box3DConvexPolygonShapeImpl3D::~Box3DConvexPolygonShapeImpl3D() {
	if (hull != nullptr) {
		b3DestroyHull(hull);
		hull = nullptr;
	}
}

Variant Box3DConvexPolygonShapeImpl3D::get_data() const {
	return points;
}

void Box3DConvexPolygonShapeImpl3D::set_data(const Variant& p_data) {
	ERR_FAIL_COND(p_data.get_type() != Variant::PACKED_VECTOR3_ARRAY);
	points = p_data;
	_rebuild_hull();
}

void Box3DConvexPolygonShapeImpl3D::_rebuild_hull() {
	if (hull != nullptr) {
		b3DestroyHull(hull);
		hull = nullptr;
	}

	const int count = points.size();
	if (count < 4) {
		return;
	}

	LocalVector<b3Vec3> b3_points;
	b3_points.resize(count);

	Vector3 min_point = points[0];
	Vector3 max_point = points[0];

	for (int i = 0; i < count; i++) {
		b3_points[i] = godot_to_b3(points[i]);
		min_point = min_point.min(points[i]);
		max_point = max_point.max(points[i]);
	}

	aabb = AABB(min_point, max_point - min_point);

	// A REJECTED HULL IS A BODY WITH NO COLLIDER, and Godot is never told.
	//
	// b3CreateHull answers NULL when the finished hull exceeds any of Box3D's uint8
	// index limits -- 128 vertices, 128 faces, 2*128 half-edges -- and the only trace is
	// a b3Log line. The shape then attaches nothing, so the object falls through the
	// world while every layer above it believes it has a collider. Capping the vertex
	// budget does not avoid this on its own: b3CreateHull already clamps the budget to
	// 128 vertices internally, and a 128-vertex hull triangulates to 252 faces and 756
	// half-edges, so the caps that bite are the ones the caller cannot set.
	//
	// So ask for a hull we can afford, and give ground until one fits. The bound worth
	// knowing is Euler's: a fully triangulated hull on V vertices has 2V-4 faces and
	// 6V-12 half-edges, so V <= 44 can never exceed either limit. Box3D merges coplanar
	// faces, so hulls well past 44 vertices usually do fit -- which is why the full
	// budget is tried first and 44 is the floor rather than the policy. 44 itself cannot
	// fail on face or edge count, so a failure there is a degenerate point cloud and no
	// further retry would help.
	static const int budgets[] = {128, 96, 64, 44};

	const int requested = MIN(count, budgets[0]);
	{
		// Every attempt but the last is an expected failure, and Box3D logs each one.
		// Unmuted, a scene full of detailed hulls reports hundreds of "exceeds limit"
		// lines for shapes that all ended up building fine.
		Box3DLogMute mute;
		for (int i = 0; i < 4; i++) {
			const int budget = MIN(requested, budgets[i]);
			hull = b3CreateHull(b3_points.ptr(), count, budget);
			if (hull != nullptr) {
				return;
			}
			if (budget <= budgets[3]) {
				break;
			}
		}
	}

	// Every budget refused it. Say so once, in Godot's voice: b3Log has already printed
	// the arithmetic, but nothing so far has said which shape it belongs to or that the
	// consequence is a missing collider.
	ERR_PRINT(vformat(
			"Box3D could not build a convex hull from %d points; this shape will have no "
			"collision. The point cloud is likely degenerate (coplanar, collinear, or "
			"duplicated points).",
			count));
}
