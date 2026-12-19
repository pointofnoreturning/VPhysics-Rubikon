//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#pragma once
#include "rubikon/collide.h"
#include "rubikon/rnmath.inl"
#include <cstring>

namespace RnContactGeometry
{
inline void Reset( RnManifold& m )
{
	m.pointCount = 0;
	m.twistImpulse = m.tangentImpulses[0] = m.tangentImpulses[1] = 0;
}

inline void Begin( RnManifold& m, RnManifold const& old, RnVector3 center, RnVector3 n )
{
	m.pointCount = 0;
	m.worldPoint = center;
	m.normal = n;
	m.tangents[0] = (std::abs( n.x ) < RnGeometryMath::TangentAxisThreshold
		? RnVector3{ 0,n.z,-n.y }
		: RnVector3{ n.y,-n.x,0 }).Unit();
	m.tangents[1] = m.tangents[0].Cross( n );
	rnProjectFriction( m, old );
}

inline void AddPoint( RnManifold& m, RnTransform const& a, RnVector3 pa, RnTransform const& b, RnVector3 pb, int triangle,
                      unsigned key, float impulse )
{
	RnManifoldPoint& p = m.points[m.pointCount++];
	p.localPointA = a.InverseTransformPoint( pa );
	p.localPointB = b.InverseTransformPoint( pb );
	p.featureKey = key;
	p.triangleIndex = triangle;
	p.isNew = impulse < 0;
	p.normalImpulse = p.isNew ? 0 : impulse;
}

inline unsigned Key( RnFeaturePair pair )
{
	unsigned key;
	std::memcpy( &key, &pair, sizeof(key) );
	return key;
}
}
