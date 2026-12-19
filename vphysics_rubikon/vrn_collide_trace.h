//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#pragma once

#include "vphysics_interface.h"

class VRnTrace
{
	VRnTrace() = delete;

public:
	static void CastRay( const Ray_t& ray, unsigned mask, IConvexInfo* info, const CPhysCollide* target,
		const Vector& origin, const QAngle& angles, trace_t* trace );
	static void CollideShapeVsShape( const Vector& start, const Vector& end, const CPhysCollide* moving,
		const QAngle& sweepAngles, const CPhysCollide* target, const Vector& origin,
		const QAngle& angles, trace_t* trace );
};
