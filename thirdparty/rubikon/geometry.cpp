//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#include "rubikon/geometry.inl"
#include "timer.h"
#include "geometry.h"
#include <algorithm>
#include <cfloat>
#include <cmath>
#include <ctime>

using RnGeometryMath::Along;
using RnGeometryMath::ClampUnit;

constexpr float minLengthSquared = 100.0f * FLT_EPSILON;

bool RnClosestApproachResult::IsNormalized() const
{
	return fractionA >= 0 && fractionA <= 1 && fractionB >= 0 && fractionB <= 1;
}

void rnClosestApproachLines( RnClosestApproachResult& out, RnVector3 const& a, RnVector3 const& u, RnVector3 const& b, RnVector3 const& v )
{
	float uu = u.LengthSquared(), uv = u.Dot( v ), vv = v.LengthSquared();
	float det = uv * uv - uu * vv;
	float s, t;

	if ( det * det < RnGeometryMath::ZeroThreshold )
	{
		// Parallel lines use the second origin as the reference point.
		s = (b - a).Dot( u ) / uu;
		t = 0;
	}
	else
	{
		RnVector3 delta = a - b;
		float du = delta.Dot( u ), dv = delta.Dot( v );
		s = (vv * du - dv * uv) / det;
		t = (du * uv - dv * uu) / det;
	}

	out = { Along( a, u, s ), s, Along( b, v, t ), t };
}

void rnClosestApproachSegments( RnClosestApproachResult& out, RnVector3 const& a, RnVector3 const& endA, RnVector3 const& b, RnVector3 const& endB )
{
	RnVector3 u = endA - a, v = endB - b, delta = a - b;
	float uu = u.LengthSquared(), vv = v.LengthSquared();
	float du = delta.Dot( u ), dv = delta.Dot( v );

	if ( uu < minLengthSquared )
	{
		float t = vv < minLengthSquared ? 0 : ClampUnit( dv / vv );
		out = { a, 0, vv < minLengthSquared ? b : Along( b, v, t ), t };
		return;
	}

	if ( vv < minLengthSquared )
	{
		float s = ClampUnit( -du / uu );
		out = { Along( a, u, s ), s, b, 0 };
		return;
	}

	float uv = u.Dot( v );
	float det = uu * vv - uv * uv;
	float s = det > RnGeometryMath::ZeroThreshold ? ClampUnit( (dv * uv - vv * du) / det ) : 0;
	float t = (dv + s * uv) / vv;
	// When B clamps to an endpoint, project that endpoint back onto A.
	if ( t < 0 )
	{
		t = 0;
		s = ClampUnit( -du / uu );
	}
	else if ( t > 1 )
	{
		t = 1;
		s = ClampUnit( (uv - du) / uu );
	}

	out = { Along( a, u, s ), s, Along( b, v, t ), t };
}

RnVector3 rnClosestPointOnSegment( RnVector3 const& a, RnVector3 const& b, RnVector3 const& point )
{
	RnVector3 ab = b - a;
	float projection = (point - a).Dot( ab );
	if ( projection <= 0 )
		return a;

	float lengthSquared = ab.LengthSquared();

	if ( projection > lengthSquared )
		return b;

	return Along( a, ab, projection / lengthSquared );
}

RnVector3 rnClosestPointOnTriangle( RnVector3 const& a, RnVector3 const& b, RnVector3 const& c, RnVector3 const& point )
{
	RnVector3 ab = b - a, ac = c - a;
	RnVector3 ap = point - a, bp = point - b, cp = point - c;
	float d1 = ap.Dot( ab ), d2 = ap.Dot( ac );
	if ( d1 <= 0 && d2 <= 0 )
		return a;

	float d3 = bp.Dot( ab ), d4 = bp.Dot( ac );
	if ( d3 >= 0 && d3 >= d4 )
		return b;

	float vc = d1 * d4 - d2 * d3;
	if ( vc <= 0 && d1 >= 0 && d3 <= 0 )
		return Along( a, ab, d1 / (d1 - d3) );

	float d5 = cp.Dot( ab ), d6 = cp.Dot( ac );

	if ( d6 >= 0 && d6 >= d5 )
		return c;

	float vb = d2 * d5 - d1 * d6;
	if ( vb <= 0 && d2 >= 0 && d6 <= 0 )
		return Along( a, ac, d2 / (d2 - d6) );

	float va = d3 * d6 - d4 * d5;
	if ( va <= 0 && d4 >= d3 && d5 >= d6 )
		return Along( b, c - b, (d4 - d3) / ((d5 - d6) + (d4 - d3)) );

	float sum = va + vb + vc;
	return Along( Along( a, ab, vb / sum ), ac, vc / sum );
}

float rnIntersectSegmentTriangle( RnVector3 const& start, RnVector3 const& end, RnVector3 const& a, RnVector3 const& b, RnVector3 const& c )
{
	RnVector3 ab = b - a, ac = c - a, normal = ab.Cross( ac );
	RnVector3 reverse = start - end;
	float denominator = reverse.Dot( normal );
	if ( denominator <= 0 )
		return 1;

	RnVector3 offset = start - a;
	float distance = offset.Dot( normal );
	if ( distance < 0 || distance > denominator )
		return 1;

	RnVector3 edge = reverse.Cross( offset );
	float u = ac.Dot( edge ), minusV = ab.Dot( edge );
	if ( u < 0 || u > denominator || minusV > 0 || u - minusV > denominator )
		return 1;

	return distance / denominator;
}

float rnIntersectSegmentSphere( RnVector3 const& start, RnVector3 const& end, RnVector3 const& center, float radius )
{
	RnVector3 offset = start - center;
	float c = offset.LengthSquared() - radius * radius;
	if ( c <= 0 )
		return 0;

	RnVector3 direction = end - start;
	float b = offset.Dot( direction );
	float a = direction.LengthSquared();

	if ( b > 0 || a < minLengthSquared )
		return 1;

	float discriminant = b * b - a * c;
	return discriminant < 0 ? 1 : -(b + std::sqrt( discriminant )) / a;
}

void rnInvert( float* inverse, float* matrix, int size, int stride )
{
	// Gauss-Jordan without pivoting. The input is reduced in place.
	std::fill_n( inverse, std::ptrdiff_t( size ) * stride, 0.0f );

	for ( int i = 0; i < size; ++i )
		inverse[i * stride + i] = 1;

	for ( int i = 0; i < size; ++i )
	{
		int pivot = i * stride;
		float scale = 1.0f / matrix[pivot + i];

		for ( int j = i; j < size; ++j )
			matrix[pivot + j] *= scale;

		for ( int j = 0; j <= i; ++j )
			inverse[pivot + j] *= scale;

		for ( int row = i + 1; row < size; ++row )
		{
			int base = row * stride;
			float factor = matrix[base + i];
			if ( factor == 0 )
				continue;

			for ( int j = 0; j <= i; ++j )
				inverse[base + j] -= inverse[pivot + j] * factor;

			for ( int j = i; j < size; ++j )
				matrix[base + j] -= matrix[pivot + j] * factor;
		}
	}

	for ( int i = size - 1; i > 0; --i )
	{
		int pivot = i * stride;

		for ( int row = i - 1; row >= 0; --row )
		{
			int base = row * stride;
			float factor = matrix[base + i];
			if ( factor == 0 )
				continue;

			for ( int j = size - 1; j >= 0; --j )
				inverse[base + j] -= inverse[pivot + j] * factor;

			for ( int j = size - 1; j >= i; --j )
				matrix[base + j] -= matrix[pivot + j] * factor;
		}
	}
}

unsigned long long rnGetTicks()
{
	timespec now{};
	clock_gettime( CLOCK_MONOTONIC, &now );
	return now.tv_sec * 1000000000ULL + now.tv_nsec;
}

unsigned long long rnGetTicksPerSecond()
{
	return 1000000000ULL;
}

float rnTicksToSeconds( unsigned long long ticks )
{
	return static_cast<float>( ticks ) * 1e-9f;
}

float rnTicksToMilliSeconds( unsigned long long ticks )
{
	return static_cast<float>( ticks ) * 1e-6f;
}
