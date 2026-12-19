//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#include "rubikon/hullshape.h"
#include "rubikon/geometry.inl"
#include "shapecast.h"
#include <algorithm>
#include <cfloat>
#include <cmath>

constexpr float radius = RnGeometryMath::HullRadius;

template <class Visit>
static void ForEachTriangle( const RnHull& hull, Visit visit )
{
	const RnHull::HalfEdge* edges = hull.edges.Get();

	for ( int i = 0; i < hull.faceCount; ++i )
	{
		int first = hull.faceEdges.Get()[i];
		int previous = edges[first].next;

		for ( int e = edges[previous].next; e != first; e = edges[e].next )
		{
			visit( edges[first].origin, edges[previous].origin, edges[e].origin );
			previous = e;
		}
	}
}

// Signed volume and first moment of a tetrahedron with its apex on the water plane.
static float Tetrahedron( RnVector3& moment, RnVector3 origin, RnVector3 a, RnVector3 b, RnVector3 c )
{
	float volume = (origin - a).Dot( (c - a).Cross( b - a ) ) / 6;
	moment += (a + b + c + origin) * (0.25f * volume);
	return volume;
}

float RnHullShape::ComputeVolume() const
{
	return hull->volume;
}

RnBounds3 RnHullShape::ComputeBounds( const RnTransform& transform ) const
{
	return RnGeometryMath::TransformBounds( hull->bounds, transform, radius );
}

RnVector3 RnHullShape::ComputeCentroid( const RnTransform& transform ) const
{
	return transform.TransformPoint( hull->centroid );
}

float RnHullShape::ComputeOrthographicArea( const RnVector3& direction ) const
{
	const RnVector3* p = hull->vertices.Get();
	float area = 0;
	ForEachTriangle( *hull, [&]( int i, int j, int k ) {
		RnVector3 normal = (p[j] - p[i]).Cross( p[k] - p[i] );
		area += std::max( 0.0f, normal.Dot( direction ) );
	} );
	return area * 0.5f;
}

float RnHullShape::GetMinMotionRadius() const
{
	float distance = FLT_MAX;

	for ( int i = 0; i < hull->faceCount; ++i )
	{
		const RnPlane3& plane = hull->planes.Get()[i];
		distance = std::min( distance, plane.distance - plane.normal.Dot( hull->centroid ) );
	}

	return distance;
}

RnMassProperties RnHullShape::ComputeMassProperties() const
{
	float mass = material.density * hull->volume;
	RnMat3 inertia = rnSteiner( mass, hull->centroid );

	for ( int i = 0; i < 9; ++i )
		inertia.elements[i] += material.density * hull->inertia[i];

	return { mass, inertia, hull->centroid };
}

RnTOIProxy RnHullShape::GetTOIProxy() const
{
	return { hull->vertexCount, hull->vertices.Get(), radius, hull };
}

float RnHullShape::GetMaxMotionRadius( const RnVector3& point ) const
{
	float squared = 0;

	for ( int i = 0; i < hull->vertexCount; ++i )
	{
		RnVector3 delta = hull->vertices.Get()[i] - point;
		squared = std::max( squared, delta.LengthSquared() );
	}

	return std::sqrt( squared );
}

RnGJKProxy RnHullShape::GetGJKProxy() const
{
	return { hull->vertexCount, hull->vertices.Get() };
}

RnHullShape::CastResult RnHullShape::CastRay( const RnVector3& start, const RnVector3& end, float maxFraction ) const
{
	RnVector3 delta = end - start;
	float enter = 0, exit = 1;
	int face = -1;

	for ( int i = 0; i < hull->faceCount; ++i )
	{
		const RnPlane3& plane = hull->planes.Get()[i];
		float speed = plane.normal.Dot( delta );
		float distance = plane.distance - plane.normal.Dot( start );

		if ( speed == 0 )
		{
			if ( distance < 0 )
				return {};

			continue;
		}

		float t = distance / speed;

		if ( speed > 0 )
		{
			exit = std::min( t, exit );
		}
		else if ( t > enter )
		{
			enter = t;
			face = i;
		}

		if ( enter > exit )
			return {};
	}

	if ( !(enter < maxFraction) )
		return {};

	return { enter, start + delta * enter, hull->planes.Get()[face].normal, -1 };
}

RnHullShape::CastResult RnHullShape::CastShape( const RnTransform& start, const RnVector3& end, const RnGeometry& geometry,
                                               const RnBounds3&, float maxFraction ) const
{
	RnTransform identity{ {}, { 0, 0, 0, 1 } };
	RnTOIProxy moving( geometry.count, geometry.vertices, geometry.radius, nullptr );

	RnTOIQuery hit = rnTOI( identity, {}, GetTOIProxy(), start, end, moving, maxFraction, 32 );
	if ( hit.state == RnTOIQuery::Overlapped )
		return { 0, {}, {}, -1 };

	if ( hit.state != RnTOIQuery::Touching )
		return {};

	return { hit.time, hit.pointA, RnShapeCast::CastNormal( hit ), -1 };
}

void RnHullShape::GetShapeBuffer( RnShapeBuffer& out ) const
{
	out.triangles.clear();
	out.edges.clear();
	out.vertices.clear();

	if ( hull->vertexCount > 0 )
		out.vertices.assign( hull->vertices.Get(), hull->vertices.Get() + hull->vertexCount );

	ForEachTriangle( *hull, [&]( int i, int j, int k ) {
		out.triangles.Append( { i, j, k } );
	} );

	const RnHull::HalfEdge* edges = hull->edges.Get();

	for ( int i = 0; i < hull->edgeCount; i += 2 )
	{
		out.edges.PushBack( edges[i].origin );
		out.edges.PushBack( edges[i+1].origin );
	}

	out.triangleCount = static_cast<int>( out.triangles.size() / 3 );
	out.edgeCount = hull->edgeCount / 2;
	out.vertexCount = hull->vertexCount;
}

float rnClipTriangle( RnVector3& moment, const RnVector3& origin, const RnVector3& a, const RnVector3& b, const RnVector3& c,
                      float da, float db, float dc )
{
	// The caller orders the triangle so edge AB crosses the plane.
	RnVector3 ab = a + (b - a) * (da / (da - db));

	if ( da < 0 )
	{
		if ( dc < 0 )
		{
			RnVector3 bc = b + (c - b) * (db / (db - dc));
			float volume = Tetrahedron( moment, origin, ab, bc, a );
			return volume + Tetrahedron( moment, origin, bc, c, a );
		}

		RnVector3 ac = a + (c - a) * (da / (da - dc));
		return Tetrahedron( moment, origin, ab, ac, a );
	}

	if ( dc < 0 )
	{
		RnVector3 ac = a + (c - a) * (da / (da - dc));
		float volume = Tetrahedron( moment, origin, ab, b, c );
		return volume + Tetrahedron( moment, origin, ab, c, ac );
	}

	RnVector3 bc = b + (c - b) * (db / (db - dc));
	return Tetrahedron( moment, origin, ab, b, bc );
}

RnWaterDisplacement RnHullShape::ComputeWaterDisplacement( const RnPlane3& plane ) const
{
	const RnVector3* p = hull->vertices.Get();
	RnArray<float> depths( hull->vertexCount );

	int submerged = -1;

	for ( int i = 0; i < hull->vertexCount; ++i )
	{
		depths[i] = plane.normal.Dot( p[i] ) - plane.distance;

		if ( depths[i] < -1e-6f )
			submerged = i;
	}

	if ( submerged < 0 )
		return {};

	RnVector3 origin = p[submerged] - plane.normal * depths[submerged];
	RnVector3 moment{};
	float volume = 0;
	ForEachTriangle( *hull, [&]( int i, int j, int k ) {
		float a = depths[i], b = depths[j], c = depths[k];

		if ( a*b < 0 )
			volume += rnClipTriangle( moment, origin, p[i], p[j], p[k], a, b, c );
		else if ( a*c < 0 )
			volume += rnClipTriangle( moment, origin, p[k], p[i], p[j], c, a, b );
		else if ( b*c < 0 )
			volume += rnClipTriangle( moment, origin, p[j], p[k], p[i], b, c, a );
		else if ( a < 0 || b < 0 || c < 0 )
			volume += Tetrahedron( moment, origin, p[i], p[j], p[k] );
	} );

	if ( volume <= 1e-6f )
		return {};

	return { volume, moment / volume };
}

RnHullShape::RnHullShape( RnBody* owner, RnHull* value, const RnMaterial& mat, const RnFilter& mask )
	: RnShape( owner, RnShapeType{2}, mat, mask )
	, hull( value )
{
}

RnHullShape::~RnHullShape() = default;
