//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#pragma once

#include "rnmath.inl"
#include "serialize.h"

namespace RnGeometryMath
{
inline RnPlane3 TransformPlane( RnTransform const& frame, RnPlane3 plane )
{
	RnVector3 normal = frame.orientation.Rotate( plane.normal );
	return { normal, plane.distance + normal.Dot( frame.position ) };
}

inline RnBounds3 Merge( RnBounds3 a, RnBounds3 b )
{
	return { a.mins.Min( b.mins ), a.maxs.Max( b.maxs ) };
}
inline RnVector3 BoundsCenter( RnBounds3 b )
{
	return (b.mins + b.maxs) * 0.5f;
}

inline float SurfaceArea( RnBounds3 b )
{
	RnVector3 d = b.maxs - b.mins;
	float half = d.x*d.y + d.y*d.z + d.x*d.z;
	return half + half;
}

inline RnBounds3 TransformBounds( const RnBounds3& bounds, const RnTransform& transform, float radius )
{
	RnVector3 margin{ radius, radius, radius };
	RnVector3 lo = bounds.mins - margin, hi = bounds.maxs + margin;
	RnVector3 center = transform.TransformPoint( (lo + hi) * 0.5f );
	RnVector3 half = (hi - lo) * 0.5f;
	// Project the expanded local box using the absolute rotation matrix.
	RnVector3 rows[3];
	transform.orientation.RotationRows( rows );
	RnVector3 e{ rows[0].Abs().Dot( half ), rows[1].Abs().Dot( half ), rows[2].Abs().Dot( half ) };
	return { center - e, center + e };
}

inline bool Contains( RnBounds3 a, RnBounds3 b )
{
	return a.mins.x <= b.mins.x && a.mins.y <= b.mins.y && a.mins.z <= b.mins.z &&
		   a.maxs.x >= b.maxs.x && a.maxs.y >= b.maxs.y && a.maxs.z >= b.maxs.z;
}

inline RnVector3 Along( RnVector3 origin, RnVector3 direction, float t )
{
	return origin + direction * t;
}

inline float ClampUnit( float t )
{
	return std::fmax( 0.0f, std::fmin( t, 1.0f ) );
}
}
