#pragma once

// Extension-wide lifecycle hooks.

void box3d_initialize();

void box3d_deinitialize();

// The physics/box3d/worker_count setting, or the detected core count when it is 0 (auto).
int box3d_worker_count();

// Silences b3Log for the duration of a scope.
//
// Box3D reports a refused hull by logging and returning NULL, which is the right contract
// for a library but the wrong one for a caller that is deliberately probing: the convex
// shape builder retries with smaller vertex budgets until one fits, and every attempt
// before the last is an EXPECTED failure. Left alone those attempts triple the log volume
// of a scene and read as hundreds of errors in a run that ended up building every shape.
//
// Mute only around a call whose failure you are prepared to handle. A genuine failure
// should still be reported -- in Godot's voice, by the caller, saying what was lost.
class Box3DLogMute {
public:
	Box3DLogMute();
	~Box3DLogMute();

	Box3DLogMute(const Box3DLogMute&) = delete;
	Box3DLogMute& operator=(const Box3DLogMute&) = delete;
};
