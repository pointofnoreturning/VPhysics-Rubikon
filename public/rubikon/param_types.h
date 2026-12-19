//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#pragma once

#include "rnmath.h"
#include <cstddef>

struct RnManifoldPoint
{
	RnVector3 localPointA;
	RnVector3 localPointB;
	float normalImpulse;
	unsigned int featureKey;
	int triangleIndex;
	unsigned char triangleFeature; // 0 unclassified, 1..3 vertex, 4..6 edge, 7 face.
	bool isNew;
	// Clearing leaves the final two bytes untouched.
	unsigned char padding[2];
};

struct RnManifold
{
	RnVector3 worldPoint;
	RnVector3 normal;
	RnVector3 tangents[2];
	float twistImpulse;
	float tangentImpulses[2];
	int pointCount;
	RnManifoldPoint points[4];
};

void rnClearManifoldPoint( RnManifoldPoint& point );
void rnClearManifold( RnManifold& manifold );
float rnFindImpulse( const RnManifold& manifold, unsigned int featureKey );
void rnProjectFriction( RnManifold& manifold, const RnManifold& previous );
