//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#include "rubikon/param_types.h"
#include "rubikon/rnmath.inl"

void rnClearManifoldPoint( RnManifoldPoint& point )
{
	point.localPointA = {};
	point.localPointB = {};
	point.normalImpulse = 0;
	point.featureKey = ~0u;
	point.triangleIndex = -1;
	point.triangleFeature = 0;
	point.isNew = true;
}

void rnClearManifold( RnManifold& manifold )
{
	manifold.worldPoint = {};
	manifold.normal = {};
	manifold.tangents[0] = {};
	manifold.tangents[1] = {};
	manifold.twistImpulse = 0;
	manifold.tangentImpulses[0] = 0;
	manifold.tangentImpulses[1] = 0;
	manifold.pointCount = 0;

	for ( RnManifoldPoint& point : manifold.points )
		rnClearManifoldPoint( point );
}

float rnFindImpulse( const RnManifold& manifold, unsigned int featureKey )
{
	for ( int i = 0; i < manifold.pointCount; ++i )
	{
		const RnManifoldPoint& point = manifold.points[i];

		if ( point.featureKey == featureKey )
			return point.normalImpulse;
	}

	return -1.0f;
}

void rnProjectFriction( RnManifold& manifold, const RnManifold& previous )
{
	RnVector3 friction = previous.tangents[0] * previous.tangentImpulses[0] + previous.tangents[1] * previous.tangentImpulses[1];
	manifold.tangentImpulses[0] = manifold.tangents[0].Dot( friction );
	manifold.tangentImpulses[1] = manifold.tangents[1].Dot( friction );
	manifold.twistImpulse = (previous.normal * previous.twistImpulse).Dot( manifold.normal );
}
