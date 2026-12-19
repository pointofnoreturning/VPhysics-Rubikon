//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#include "rubikon/toi.h"
#include "rubikon/rnmath.inl"
#include "rubikon/gjkfeatures.h"
#include "simplex.h"
#include <algorithm>
#include <cmath>

static RnVector3 EdgeAxis( const RnTransform& a, RnVector3 u, const RnTransform& b, RnVector3 v )
{
	return a.orientation.Rotate( u ).Cross( b.orientation.Rotate( v ) ).Unit();
}

static float Target( const RnTOIProxy& a, const RnTOIProxy& b )
{
	return std::max( RnGeometryMath::LinearSlop, a.GetRadius() + b.GetRadius() - 3 * RnGeometryMath::LinearSlop );
}

RnTransform RnSweep::At( float time ) const
{
	RnQuaternion a = startRotation, b = endRotation;
	float s = 1 - time;
	float u = a.Dot( b ) < 0 ? -s : s;
	RnQuaternion q{ a.x*u + b.x*time, a.y*u + b.y*time, a.z*u + b.z*time, a.w*u + b.w*time };
	float squared = q.LengthSquared();

	if ( squared > RnGeometryMath::ZeroThreshold )
	{
		float length = std::sqrt( squared );
		q = { q.x / length, q.y / length, q.z / length, q.w / length };
	}
	else
	{
		q = {};
	}

	RnVector3 center = startCenter * s + endCenter * time;
	return { center - q.Rotate( localCenter ), q };
}

// Both edge tests use a world-space cross product oriented from A to B.
// A reversal by the end of the sweep requires a fixed separating axis.
static bool MovingEdges( const RnSweep& sa, const RnTransform& a, RnVector3 a0, RnVector3 a1,
                         const RnSweep& sb, const RnTransform& b, RnVector3 b0, RnVector3 b1,
                         RnVector3& u, RnVector3& v, RnVector3& normal )
{
	RnVector3 x = (a1 - a0).Unit(), y = (b1 - b0).Unit();
	RnVector3 n = x.Cross( y );
	float length = n.Length();
	if ( length < 0.005f )
		return false;

	normal = { n.x / length, n.y / length, n.z / length };

	if ( (b0 - a0).Dot( normal ) < 0 )
	{
		normal = -normal;
		y = -y;
	}

	u = a.InverseRotate( x );
	v = b.InverseRotate( y );
	return !rnCheckFastEdges( sa.At( 1 ), u, sb.At( 1 ), v, normal );
}

RnSeparationFunction::RnSeparationFunction() = default;

RnSeparationFunction::RnSeparationFunction( const RnSweep& sa, const RnTOIProxy* pa,
                                            const RnSweep& sb, const RnTOIProxy* pb,
                                            const RnGJKQuery& query, RnGJKSimplexCache cache, float time )
	: sweepA( sa )
	, proxyA( pa )
	, sweepB( sb )
	, proxyB( pb )
{
	if ( cache.count < 1 || cache.count > 3 )
		return;

	RnTransform a = sa.At( time ), b = sb.At( time );
	auto A = [&]( int i ) { return a.TransformPoint( pa->vertices[cache.indexA[i]] ); };
	auto B = [&]( int i ) { return b.TransformPoint( pb->vertices[cache.indexB[i]] ); };
	RnVector3 delta = B(0) - A(0);
	int na = rnUniqueCount( cache.count, cache.indexA );
	int nb = rnUniqueCount( cache.count, cache.indexB );

	if ( cache.count == 1 )
	{
		ForceFixedAxis( delta.Unit() );
	}
	else if ( cache.count == 2 && (na == 1 || nb == 1) )
	{
		RnVector3 edge = na == 1 ? B(1) - B(0) : A(1) - A(0);
		ForceFixedAxis( edge.Cross( delta.Cross( edge ) ).Unit() );
	}
	else if ( na == 3 || nb == 3 )
	{
		bool first = na == 3;
		type = first ? FaceA : FaceB;
		const RnTransform& frame = first ? a : b;
		RnVector3 p = first ? A(0) : B(0), q = first ? A(1) : B(1), r = first ? A(2) : B(2);
		RnVector3 sum = p + q + r;
		RnVector3 center{ sum.x / 3, sum.y / 3, sum.z / 3 };
		RnVector3 n = (q - p).Cross( r - p ).Unit();

		if ( ((first ? B(0) : A(0)) - center).Dot( n ) < 0 )
			n = -n;

		axis = frame.InverseRotate( n );
		point = frame.InverseTransformPoint( center );
	}
	else
	{
		int i = cache.indexA[0] == cache.indexA[1] ? 2 : 1;
		int j = cache.indexB[0] == cache.indexB[1] ? 2 : 1;
		RnVector3 n{};

		if ( MovingEdges( sa, a, A(0), A(i), sb, b, B(0), B(j), axis, point, n ) )
			type = Edges;
		else
			ForceFixedAxis( n.LengthSquared() > 0 ? n : (query.pointB - query.pointA).Unit() );
	}
}

RnSeparationFunction::Type RnSeparationFunction::GetType() const
{
	return type;
}

float RnSeparationFunction::Separation( int& i, int& j, float time, bool findSupport ) const
{
	if ( type == Unknown )
		return 0;

	RnTransform a = sweepA.At( time ), b = sweepB.At( time );
	RnVector3 n = axis;

	if ( type == Edges )
		n = EdgeAxis( a, axis, b, point );
	else if ( type == FaceA )
		n = a.orientation.Rotate( axis );
	else if ( type == FaceB )
		n = -b.orientation.Rotate( axis );

	if ( findSupport )
	{
		i = type == FaceA ? -1 : proxyA->GetSupport( a.InverseRotate( n ) );
		j = type == FaceB ? -1 : proxyB->GetSupport( b.InverseRotate( -n ) );
	}

	RnVector3 p = a.TransformPoint( type == FaceA ? point : proxyA->vertices[i] );
	RnVector3 q = b.TransformPoint( type == FaceB ? point : proxyB->vertices[j] );
	return (q - p).Dot( n );
}

float RnSeparationFunction::FindMinSeparation( int& i, int& j, float time ) const
{
	return Separation( i, j, time, true );
}

float RnSeparationFunction::Evaluate( int i, int j, float time ) const
{
	return Separation( i, j, time, false );
}

void RnSeparationFunction::ForceFixedAxis( float time )
{
	ForceFixedAxis( EdgeAxis( sweepA.At( time ), axis, sweepB.At( time ), point ) );
}

void RnSeparationFunction::ForceFixedAxis( const RnVector3& direction )
{
	type = Fixed;
	axis = direction;
	point = {};
}

RnSeparationFunction::Type RnSeparationFunction::ComputeType(
	const RnSweep& sa, const RnTOIProxy* pa, const RnSweep& sb, const RnTOIProxy* pb,
	const RnGJKQuery&, RnGJKSimplexCache cache, float time ) const
{
	RnGJKWitnessPair features = rnResolveCache( cache, pa->GetHull(), pb->GetHull() );
	if ( features.a.kind == RnGJKWitness::Face )
		return FaceA;

	if ( features.b.kind == RnGJKWitness::Face )
		return FaceB;

	if ( features.a.kind != RnGJKWitness::Edge || features.b.kind != RnGJKWitness::Edge )
		return Fixed;

	RnTransform a = sa.At( time ), b = sb.At( time );
	RnVector3 u, v, n;
	return MovingEdges( sa, a, a.TransformPoint( pa->vertices[cache.indexA[0]] ), a.TransformPoint( pa->vertices[cache.indexA[1]] ),
	                    sb, b, b.TransformPoint( pb->vertices[cache.indexB[0]] ), b.TransformPoint( pb->vertices[cache.indexB[1]] ),
	                    u, v, n ) ? Edges : Fixed;
}

RnTOIProxy::RnTOIProxy( int n, const RnVector3* points, float r, RnHull* shape )
	: RnGJKProxy( n, points )
	, radius( r )
	, hull( shape )
{
}

float RnTOIProxy::GetRadius() const
{
	return radius;
}

RnHull* RnTOIProxy::GetHull() const
{
	return hull;
}

static float RefineTime( const RnSeparationFunction& f, int i, int j, float target,
                         float low, float high, float sLow, float sHigh )
{
	float original = high;

	for ( int k = 0; k < 64; ++k )
	{
		float t = k % 2 ? low + (target - sLow) * (high - low) / (sHigh - sLow)
		                : (low + high) * 0.5f;
		float s = f.Evaluate( i, j, t );

		if ( std::abs( s - target ) <= RnGeometryMath::LinearSlop / 40 )
			return t;

		if ( s > target )
		{
			low = t;
			sLow = s;
		}
		else
		{
			high = t;
			sHigh = s;
		}
	}

	return original;
}

RnTOIQuery rnTOI( const RnSweep& sa, const RnTOIProxy& pa, const RnSweep& sb, const RnTOIProxy& pb,
                  float maxTime, int maxIterations )
{
	constexpr float tolerance = RnGeometryMath::LinearSlop / 4;
	float target = Target( pa, pb );
	RnGJKSimplexCache cache{};
	float time = 0;

	for ( int iteration = 0; iteration < maxIterations; ++iteration )
	{
		RnTransform a = sa.At( time ), b = sb.At( time );
		RnGJKQuery query = rnGJK( a, pa, b, pb, cache, 32 );
		if ( query.distance <= 0 )
			return { RnTOIQuery::Overlapped, 0, {}, {} };

		if ( query.distance <= target + tolerance )
			return { RnTOIQuery::Touching, time, query.pointA, query.pointB };

		RnSeparationFunction f( sa, &pa, sb, &pb, query, cache, time );

		float upper = maxTime;
		bool retried = false;

		for ( int step = 0; step < maxIterations; )
		{
			int i = 0, j = 0;
			float high = f.FindMinSeparation( i, j, upper );
			if ( high - target > tolerance || maxTime == time )
				return { RnTOIQuery::Separated, maxTime, {}, {} };

			if ( high >= target - tolerance )
			{
				time = upper;
				break;
			}

			float low = f.Evaluate( i, j, time );

			if ( low < target - tolerance && !retried )
			{
				// The selected features already cross at the lower bound.
				f.ForceFixedAxis( (query.pointB - query.pointA).Unit() );
				retried = true;
				step = 0;
				upper = maxTime;
				continue;
			}

			if ( low <= target + tolerance )
			{
				query = rnGJK( a, pa, b, pb, cache, 32 );
				return { RnTOIQuery::Touching, time, query.pointA, query.pointB };
			}

			upper = RefineTime( f, i, j, target, time, upper, low, high );

			if ( ++step == maxIterations && f.GetType() == RnSeparationFunction::Edges )
			{
				f.ForceFixedAxis( time );
				upper = maxTime;
				step = 1;
			}
		}
	}

	return { RnTOIQuery::Failed, time, {}, {} };
}

RnTOIQuery rnTOI( const RnTransform& startA, const RnVector3& endA, const RnTOIProxy& pa,
                  const RnTransform& startB, const RnVector3& endB, const RnTOIProxy& pb,
                  float maxTime, int maxIterations )
{
	constexpr float tolerance = RnGeometryMath::LinearSlop / 8;
	float target = Target( pa, pb );
	RnVector3 da = endA - startA.position, db = endB - startB.position;
	RnTransform a = startA, b = startB;
	RnGJKSimplexCache cache{};
	float time = 0;

	for ( int iteration = 0; iteration < maxIterations; ++iteration )
	{
		RnGJKQuery query = rnGJK( a, pa, b, pb, cache, 32 );
		if ( query.distance < target - tolerance )
			return { RnTOIQuery::Overlapped, 0, {}, {} };

		if ( query.distance <= target + tolerance )
			return { RnTOIQuery::Touching, time, query.pointA, query.pointB };

		float speed = (db - da).Dot( (query.pointB - query.pointA).Unit() );
		if ( speed >= 0 )
			return { RnTOIQuery::Separated, 1, {}, {} };

		time += (target - query.distance) / speed;

		if ( time >= maxTime )
			return { RnTOIQuery::Separated, maxTime, {}, {} };

		a.position = startA.position + da * time;
		b.position = startB.position + db * time;
	}

	return { RnTOIQuery::Failed, time, {}, {} };
}
