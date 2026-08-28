#pragma once

#include <godot_cpp/classes/physics_server3d.hpp>
#include <godot_cpp/templates/hash_set.hpp>
#include <godot_cpp/templates/local_vector.hpp>
#include <godot_cpp/variant/callable.hpp>
#include <godot_cpp/variant/rid.hpp>
#include <godot_cpp/variant/transform3d.hpp>

#include <box3d/id.h>

using namespace godot;

class Box3DAreaImpl3D;
class Box3DBodyImpl3D;
class Box3DPhysicsDirectSpaceState3D;
class Box3DShapedObjectImpl3D;

// Wraps one b3WorldId 1:1. Owns per-step event draining: b3World_Step's event arrays are
// transient (Box3D documents them as becoming invalid once bodies/shapes are destroyed),
// and _step()/_flush_queries() are separate engine-driven calls, so every event is
// converted into a queued descriptor immediately after b3World_Step returns rather than
// held onto across the _step/_flush_queries boundary (see step()).
class Box3DSpace3D {
public:
	explicit Box3DSpace3D();

	~Box3DSpace3D();

	b3WorldId get_world_id() const { return world_id; }

	// The body a joint hangs off when Godot gives it only ONE body.
	//
	// A Joint3D with a single node set is anchored to the world, and Godot expresses that
	// by passing an EMPTY RID for the other side. It is not an edge case: a door hinged to
	// a doorframe that is not itself a physics body is the everyday use of HingeJoint3D.
	// Box3D has no such convention -- every joint connects two b3BodyIds -- so the space
	// keeps one shapeless static body to stand in for the world.
	//
	// IDENTITY IS NOT ARBITRARY. With one side null, Godot core hands us that side's frame
	// in GLOBAL space rather than in any body's local space (Joint3D::_configure_joint
	// builds local_b from the joint's own global transform when body_b is null), so the
	// stand-in must sit at the origin unrotated for that frame to mean what it says. Put
	// it anywhere else and every world-anchored joint is offset by exactly that much.
	//
	// Created on first use: most spaces never hold one, and even an empty static body is a
	// broadphase entry.
	b3BodyId get_world_anchor();

	RID get_rid() const { return rid; }

	void set_rid(const RID& p_rid) { rid = p_rid; }

	bool is_active() const { return active; }

	void set_active(bool p_active) { active = p_active; }

	double get_param(PhysicsServer3D::SpaceParameter p_param) const;

	void set_param(PhysicsServer3D::SpaceParameter p_param, double p_value);

	Box3DAreaImpl3D* get_default_area() const { return default_area; }

	void set_default_area(Box3DAreaImpl3D* p_area);

	Box3DPhysicsDirectSpaceState3D* get_direct_state() const { return direct_state; }

	float get_last_step() const { return last_step; }

	bool is_flushing_queries() const { return flushing_queries; }

	void register_body(Box3DBodyImpl3D* p_body) { bodies.insert(p_body); }

	// Out-of-line: also purges the body from every area's overlap map, and the
	// area type is only forward-declared here.
	void unregister_body(Box3DBodyImpl3D* p_body);

	void register_area(Box3DAreaImpl3D* p_area) { areas.insert(p_area); }

	void unregister_area(Box3DAreaImpl3D* p_area) { areas.erase(p_area); }

	// Applies area gravity/damp overrides + constant-force accumulators, steps the world,
	// then immediately drains every Box3D event array into the pending queues below.
	void step(float p_step);

	// Drains the pending queues, invoking every queued callable directly (this call *is*
	// the deferred point, so callables run synchronously here rather than via
	// call_deferred).
	void flush_queries();

	struct AreaOverrides {
		// Area contribution only; world gravity is added on top unless replaces_world is set.
		Vector3 gravity;
		real_t linear_damp = 0.0;
		real_t angular_damp = 0.0;
		bool affects_gravity = false;
		bool replaces_world_gravity = false;
	};

	// Resolves the areas overlapping a body into the gravity and damping it should feel.
	AreaOverrides compute_area_overrides(Box3DBodyImpl3D* p_body) const;

	// How many of this space's bodies are AWAKE. Box3D's own b3Counters has no such
	// field -- bodyCount is every body in the world, asleep or not -- so INFO_ACTIVE_OBJECTS
	// answered with it could never fall, and a pile that never sleeps read exactly like one
	// that slept instantly. Counted body by body; only the monitor asks for it.
	int get_awake_body_count() const;

private:
	struct PendingAreaEvent {
		Callable callback;
		PhysicsServer3D::AreaBodyStatus status = PhysicsServer3D::AREA_BODY_ADDED;
		RID other_rid;
		uint64_t other_instance_id = 0;
	};

	void _call_body_queries();

	void _apply_area_overrides();

	void _pull_body_events();

	void _pull_sensor_events();

	void _queue_area_event(
			Box3DAreaImpl3D* p_area,
			Box3DShapedObjectImpl3D* p_other,
			PhysicsServer3D::AreaBodyStatus p_status);

	RID rid;
	b3WorldId world_id = b3_nullWorldId;
	b3BodyId world_anchor = b3_nullBodyId;
	Box3DPhysicsDirectSpaceState3D* direct_state = nullptr;
	Box3DAreaImpl3D* default_area = nullptr;

	HashSet<Box3DBodyImpl3D*> bodies;
	HashSet<Box3DAreaImpl3D*> areas;

	LocalVector<PendingAreaEvent> pending_area_events;

	float last_step = 0.0f;
	bool active = false;
	bool flushing_queries = false;

};
