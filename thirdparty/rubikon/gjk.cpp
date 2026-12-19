//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#include "simplex.h"
#include "rubikon/rnmath.inl"
#include <cfloat>
#include <cmath>

RnGJKProxy::RnGJKProxy( int n, const RnVector3* points )
	: count(n)
	, vertices(points)
{
}

int RnGJKProxy::GetSupport( const RnVector3& direction ) const
{
	int best = 0;
	float maximum = 0;

	for ( int i = 1; i < count; ++i )
	{
		float projection = (vertices[i] - vertices[0]).Dot( direction );

		if ( projection > maximum )
		{
			best = i;
			maximum = projection;
		}
	}

	return best;
}

static int Support( const RnTransform& transform, const RnGJKProxy& proxy, RnVector3 direction, RnVector3& point )
{
	RnQuaternion q = transform.orientation;
	int i = proxy.GetSupport( q.Conjugate().Rotate( direction ) );
	point = transform.position + q.Rotate( proxy.vertices[i] );
	return i;
}

RnGJKQuery rnGJK( const RnTransform& a, const RnGJKProxy& pa, const RnTransform& b, const RnGJKProxy& pb,
                  RnGJKSimplexCache& cache, int maxIterations )
{
	RnGJKSimplex simplex;
	simplex.ReadCache( a, pa, b, pb, cache );

	RnGJKSimplex last = simplex;
	float best = FLT_MAX;

	for ( int i = 0; i < maxIterations; ++i )
	{
		if ( !simplex.Solve() )
		{
			simplex = last;
			break;
		}

		if ( simplex.count == 4 )
			break;

		RnVector3 p = simplex.GetClosestPoint();
		float distanceSquared = p.LengthSquared();

		if ( distanceSquared >= best )
		{
			simplex = last;
			break;
		}

		best = distanceSquared;
		RnVector3 direction = simplex.GetSearchDirection();

		if ( direction.LengthSquared() < RnGeometryMath::ZeroThreshold )
			break;

		RnVector3 pointA, pointB;
		int ia = Support( a, pa, -direction, pointA );
		int ib = Support( b, pb, direction, pointB );
		last = simplex;

		if ( !simplex.AddVertex( ia, pointA, ib, pointB ) )
			break;
	}

	RnGJKQuery result;
	simplex.BuildWitnessPoints( result.pointA, result.pointB );
	simplex.WriteCache( cache );

	RnVector3 delta = result.pointB - result.pointA;
	result.distance = delta.Length();
	return result;
}

RnGJKQuery rnGJK( const RnTransform& a, const RnGJKProxy& pa, const RnTransform& b, const RnGJKProxy& pb, int maxIterations )
{
	RnGJKSimplexCache cache{};
	return rnGJK( a, pa, b, pb, cache, maxIterations );
}
