//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#pragma once

#include "rubikon/rnmath.inl"
#include "geometry.h"
#include "rubikon/shape.h"
#include "rubikon/toi.h"

namespace RnShapeCast
{
inline RnShape::CastResult CastSphereRay( RnVector3 start, RnVector3 end, RnVector3 center, float radius, float maxFraction,
                                          bool allowZero )
{
	float t = rnIntersectSegmentSphere( start, end, center, radius );

	if ( !(t < maxFraction && (allowZero ? t >= 0 : t > 0)) )
		return {};

	RnVector3 point = start.Lerp( end, t );
	RnVector3 n = point - center;
	return { t, point, n / radius, -1 };
}

// Casts return a zero normal for unordered lengths as well as tiny ones.
inline RnVector3 CastNormal( const RnTOIQuery& hit )
{
	return (hit.pointB - hit.pointA).UnitOr( {} );
}

// Sphere and capsule witnesses lie on the center or axis. Offset to the surface.
inline RnShape::CastResult CastRoundedShape( const RnTOIProxy& target, float radius, const RnTransform& start,
                                             RnVector3 end, const RnGeometry& geometry, float maxFraction )
{
	RnTransform identity{ {}, { 0, 0, 0, 1 } };
	RnTOIProxy moving( geometry.count, geometry.vertices, geometry.radius, nullptr );

	RnTOIQuery hit = rnTOI( identity, {}, target, start, end, moving, maxFraction, 32 );
	if ( hit.state == RnTOIQuery::Overlapped )
		return { 0, {}, {}, -1 };

	if ( hit.state != RnTOIQuery::Touching )
		return {};

	RnVector3 n = CastNormal( hit );
	RnVector3 offset = n * radius;
	return { hit.time, hit.pointA + offset, n, -1 };
}
}
