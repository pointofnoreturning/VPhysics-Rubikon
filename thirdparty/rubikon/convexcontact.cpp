//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#include "rubikon/convexcontact.h"
#include "contactgeometry.h"
#include "capsuleshape.h"
#include "rubikon/hullshape.h"
#include "rubikon/sphereshape.h"
#include "clipping.h"
#include "geometry.h"
#include <new>

using Shape = RnShape const*;
using Cache = RnContactCache;

void RnConvexContact::Collide()
{
	// The world orders shapes by increasing type before construction.
	static RnCollisionFunction* const matrix[4][4] = {
		{ rnCollideSpheres, rnCollideSphereCapsule, rnCollideSphereHull },
		{ nullptr, rnCollideCapsules, rnCollideCapsuleHull },
		{ nullptr, nullptr, rnCollideHulls }, {}
	};
	RnCollisionFunction* collide = matrix[int(shapes[0]->type)][int(shapes[1]->type)];
	collide( manifolds[0], GetBodyTransform( bodies[0] ), shapes[0], GetBodyTransform( bodies[1] ), shapes[1], cache );
}

void rnCollideHulls( RnManifold& m, RnTransform const& a, Shape sa, RnTransform const& b, Shape sb, Cache& cache )
{
	rnCollide( m, a, static_cast<const RnHullShape*>(sa)->GetHull(), b,
	           static_cast<const RnHullShape*>(sb)->GetHull(), cache.sat, -1 );
}

static void Separate( RnManifold& m, Cache& cache )
{
	RnContactGeometry::Reset( m );
	cache = {};
}

static void ContactPoint( RnManifold& m, RnTransform const& a, RnVector3 pa, RnTransform const& b, RnVector3 pb, RnVector3 n, int triangle,
                   bool matchKey = true )
{
	float impulse = matchKey
		? rnFindImpulse( m, 0 )
		: ( m.pointCount == 1 ? m.points[0].normalImpulse : -1 );
	RnManifold old = m;
	RnContactGeometry::Begin( m, old, pa, n );
	RnContactGeometry::AddPoint( m, a, pa, b, pb, triangle, 0, impulse );
}

void RnContactGeometry::Rounded( RnManifold& m, RnTransform const& a, RnVector3 x, float ra, RnTransform const& b, RnVector3 y, float rb,
                                 Cache& cache, int triangle, float margin )
{
	RnVector3 delta = y - x;
	float limit = ra + rb + margin;

	if ( delta.LengthSquared() > limit*limit )
		return Separate( m, cache );

	RnVector3 n = delta.UnitOr( { 0, 1, 0 } );
	ContactPoint( m, a, x + n * ra, b, y - n * rb, n, triangle );
}

void RnContactGeometry::CapsuleHull( RnManifold& m, RnTransform const& a, RnCapsule const& capsule, RnTransform const& b,
                                     RnHull const* hull, Cache& cache, int triangle )
{
	RnGJKQuery q = rnGJK( a, {2, capsule.endpoints}, b, {hull->vertexCount, hull->vertices.Get()}, cache.simplex, 32 );
	if ( q.distance > capsule.radius + RnGeometryMath::HullRadius )
		return Separate( m, cache );

	if ( q.distance < 100*FLT_EPSILON )
	{
		cache = {};
		return rnCollide( m, a, capsule, b, hull, triangle );
	}

	RnVector3 n = (q.pointB - q.pointA).Unit();
	int face = hull->FindSupportFace( b.InverseRotate( -n ) );
	RnClipVertex segment[2];
	rnBuildSegment( segment, a, capsule );

	if ( rnClipSegment( segment, b, hull, face ) )
	{
		RnPlane3 plane = hull->planes.Get()[face];
		RnVector3 axis = b.orientation.Rotate( plane.normal );
		float depth = std::min( axis.Dot( segment[0].position ), axis.Dot( segment[1].position ) )
		            - axis.Dot( b.position ) - plane.distance;

		if ( depth <= capsule.radius + RnGeometryMath::HullRadius && q.distance >= 0.98f*depth - RnGeometryMath::LinearSlop / 2 &&
		     rnBuildFaceContact( m, a, capsule, b, hull, {face,0,depth}, triangle ) )
			return;
	}

	ContactPoint( m, a, q.pointA + n * capsule.radius, b, q.pointB, n, triangle, false );
}

void rnCollideCapsuleHull( RnManifold& m, RnTransform const& a, Shape sa, RnTransform const& b, Shape sb, Cache& cache )
{
	RnContactGeometry::CapsuleHull( m, a, static_cast<const RnCapsuleShape*>(sa)->GetCapsule(), b,
	             static_cast<const RnHullShape*>(sb)->GetHull(), cache, -1 );
}

void rnCollideCapsules( RnManifold& m, RnTransform const& a, Shape sa, RnTransform const& b, Shape sb, Cache& cache )
{
	RnCapsule x = static_cast<const RnCapsuleShape*>(sa)->GetCapsule( a );
	RnCapsule y = static_cast<const RnCapsuleShape*>(sb)->GetCapsule( b );
	RnVector3* u = x.endpoints;
	RnVector3* v = y.endpoints;
	RnClosestApproachResult r;
	rnClosestApproachSegments( r, u[0], u[1], v[0], v[1] );

	RnVector3 delta = r.pointB - r.pointA;
	float limit = x.radius + y.radius;

	if ( delta.LengthSquared() > limit*limit )
		return Separate( m, cache );

	RnVector3 du = u[1] - u[0], dv = v[1] - v[0];
	float lu = du.Length(), lv = dv.Length();

	if ( lu >= RnGeometryMath::LinearSlop && lv >= RnGeometryMath::LinearSlop && du.Cross( dv ).Length() < 0.005f*lu*lv )
	{
		RnClipVertex segment[2];
		rnBuildSegment( segment, x );

		RnVector3 axis = dv.Unit();

		if ( rnClipSegment( segment, { -axis, -axis.Dot( v[0] ) } ) &&
		     rnClipSegment( segment, { axis, axis.Dot( v[1] ) } ) )
		{
			RnVector3 p[2], q[2], n[2];

			for ( int i = 0; i < 2; ++i )
			{
				p[i] = segment[i].position;
				q[i] = rnClosestPointOnSegment( v[0], v[1], p[i] );
				n[i] = q[i] - p[i];
			}

			if ( n[0].Length() <= limit && n[1].Length() <= limit )
			{
				// A uses the endpoint directions. B uses their normalized mean.
				for ( int i = 0; i < 2; ++i )
				{
					n[i] = n[i].UnitOr( { 0, 1, 0 } );
					p[i] = p[i] + n[i] * x.radius;
				}

				RnVector3 normal = (n[0] + n[1]).Unit();
				RnManifold old = m;
				RnContactGeometry::Begin( m, old, (p[0] + p[1]) * 0.5f, normal );

				for ( int i = 0; i < 2; ++i )
				{
					unsigned key = RnContactGeometry::Key( segment[i].feature );
					RnContactGeometry::AddPoint( m, a, p[i], b,
					          q[i] - normal * y.radius, -1, key, rnFindImpulse( old, key ) );
				}

				return;
			}
		}
	}

	RnVector3 n = delta.UnitOr( { 0, 1, 0 } );
	ContactPoint( m, a, r.pointA + n * x.radius, b, r.pointB - n * y.radius, n, -1, false );
}

void rnCollideSphereCapsule( RnManifold& m, RnTransform const& a, Shape sa, RnTransform const& b, Shape sb, Cache& cache )
{
	RnSphere x = static_cast<const RnSphereShape*>(sa)->GetSphere( a );
	RnCapsule y = static_cast<const RnCapsuleShape*>(sb)->GetCapsule( b );
	RnVector3 p = rnClosestPointOnSegment( y.endpoints[0], y.endpoints[1], x.center );
	RnContactGeometry::Rounded( m, a, x.center, x.radius, b, p, y.radius, cache, -1, 0 );
}

void rnCollideSpheres( RnManifold& m, RnTransform const& a, Shape sa, RnTransform const& b, Shape sb, Cache& cache )
{
	RnSphere x = static_cast<const RnSphereShape*>(sa)->GetSphere( a );
	RnSphere y = static_cast<const RnSphereShape*>(sb)->GetSphere( b );
	RnContactGeometry::Rounded( m, a, x.center, x.radius, b, y.center, y.radius, cache, -1, 0 );
}

float RnConvexContact::ComputeTOI( RnSweep const& a, RnSweep const& b, float maxTime )
{
	RnTOIQuery query = rnTOI( a, shapes[0]->GetTOIProxy(), b, shapes[1]->GetTOIProxy(), maxTime, 32 );
	return ComputeSafeTOI( query, a, b );
}

void rnCollideSphereHull( RnManifold& m, RnTransform const& a, Shape sa, RnTransform const& b, Shape sb, Cache& cache )
{
	RnSphere x = static_cast<const RnSphereShape*>(sa)->GetSphere( a );
	RnGJKQuery q = rnGJK( a, sa->GetGJKProxy(), b, sb->GetGJKProxy(), cache.simplex, 32 );
	if ( q.distance > x.radius + RnGeometryMath::HullRadius )
		return Separate( m, cache );

	RnVector3 n;

	if ( q.distance <= 100*FLT_EPSILON )
	{
		RnHull* hull = static_cast<const RnHullShape*>(sb)->GetHull();
		RnVector3 local = b.InverseTransformPoint( x.center );
		float best = -FLT_MAX;
		n = {0,1,0};

		for ( int i = 0; i < hull->faceCount; ++i )
		{
			RnPlane3 plane = hull->planes.Get()[i];
			float d = local.Dot( plane.normal ) - plane.distance;

			if ( d > best )
			{
				best = d;
				n = -b.orientation.Rotate( plane.normal );
			}
		}

		q.pointB = x.center + n * best;
	}
	else
	{
		n = (q.pointB - q.pointA).Unit();
	}

	ContactPoint( m, a, x.center + n * x.radius, b, q.pointB, n, -1 );
}

RnConvexContact::RnConvexContact( RnWorld* owner, RnShape* a, RnShape* b )
	: RnContact( owner, RnContactType::Convex, a, b )
{
	manifolds.resize( 1 );
	rnClearManifold( manifolds[0] );
}

RnConvexContact::~RnConvexContact() = default;
