//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#pragma once

#include "rnmath.h"
#include <cstddef>

struct RnMassProperties
{
	bool AreValid() const;

	float mass;
	RnMat3 inertia; // About the center of mass.
	RnVector3 center;
};

RnMassProperties rnComputeMassProperties( int triangleCount, int const* indices, int vertexCount,
	RnVector3 const* vertices, float density );
RnMat3 rnSphereInertia( float mass, float radius );
RnMat3 rnCylinderInertia( float mass, float radius, float height );
RnMat3 rnSteiner( float mass, RnVector3 const& offset );
