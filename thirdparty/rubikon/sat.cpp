//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#include "rubikon/sat.h"
#include "rubikon/geometry.inl"
#include "rubikon/body.h"
#include <cfloat>
#include <cmath>
#include <new>

static float ProjectHull( RnPlane3 const& plane, RnHull const* hull, int& vertex )
{
	vertex = hull->FindSupportVertex( -plane.normal );

	if ( vertex < 0 )
		return -FLT_MAX;

	return plane.normal.Dot( hull->vertices.Get()[vertex] ) - plane.distance;
}

bool RnFaceQuery::IsValid() const
{
	return face >= 0 && vertex >= 0;
}

float rnProject( RnPlane3 const& plane, RnHull const* hull )
{
	int vertex;
	return ProjectHull( plane, hull, vertex );
}

void rnQueryFaceDirections( RnFaceQuery& out, RnTransform const& a, RnCapsule const& capsule, RnTransform const& b, RnHull const* hull )
{
	RnTransform frame = RnGeometryMath::RelativeTransform( b, a );
	out = { -1, -1, -FLT_MAX };

	for ( int i = 0; i < hull->faceCount; ++i )
	{
		RnPlane3 plane = RnGeometryMath::TransformPlane( frame, hull->planes.Get()[i] );
		RnVector3 direction = -plane.normal;
		int vertex = direction.Dot( capsule.endpoints[0] ) <= direction.Dot( capsule.endpoints[1] );
		float separation = plane.normal.Dot( capsule.endpoints[vertex] ) - plane.distance;

		if ( separation > out.separation )
			out = { i, vertex, separation };
	}
}

void rnQueryFaceDirections( RnFaceQuery& out, RnTransform const& a, RnHull const* hullA, RnTransform const& b, RnHull const* hullB )
{
	RnTransform frame = RnGeometryMath::RelativeTransform( a, b );
	out = { -1, -1, -FLT_MAX };

	for ( int i = 0; i < hullA->faceCount; ++i )
	{
		int vertex;
		RnPlane3 plane = RnGeometryMath::TransformPlane( frame, hullA->planes.Get()[i] );
		float separation = ProjectHull( plane, hullB, vertex );

		if ( separation > out.separation )
			out = { i, vertex, separation };
	}
}

bool rnIsMinkowskiFace( RnVector3 const& a, RnVector3 const& b, RnVector3 const& direction )
{
	return a.Dot( direction ) * b.Dot( direction ) <= 0;
}

bool rnIsMinkowskiFace( RnVector3 const& a, RnVector3 const& b, RnVector3 const& ab, RnVector3 const& c, RnVector3 const& d, RnVector3 const& cd )
{
	float cab = c.Dot( ab );
	float bcd = b.Dot( cd );
	return cab * d.Dot( ab ) < 0 && bcd * a.Dot( cd ) < 0 && cab * bcd > 0;
}

bool RnEdgeQuery::IsValid() const
{
	return edgeA >= 0 && edgeB >= 0;
}

float rnProject( RnVector3 const& pointA, RnVector3 const& edgeA, RnVector3 const& centerA, RnVector3 const& pointB, RnVector3 const& edgeB, RnVector3 const& )
{
	RnVector3 axis = edgeA.Cross( edgeB );
	float length = axis.Length();
	if ( length < 0.005f * std::sqrt( edgeA.LengthSquared() * edgeB.LengthSquared() ) )
		return -FLT_MAX;

	axis /= length;

	if ( (pointA - centerA).Dot( axis ) < 0 )
		axis = -axis;

	return (pointB - pointA).Dot( axis );
}

struct Edge
{
	RnVector3 point, direction, normal, twinNormal;
};

static Edge ReadEdge( RnHull const* hull, int index, RnTransform const* frame = nullptr )
{
	const RnHull::HalfEdge* pair = hull->edges.Get() + index;
	const RnVector3* vertices = hull->vertices.Get();
	const RnPlane3* planes = hull->planes.Get();
	RnVector3 start = vertices[pair[0].origin], end = vertices[pair[1].origin];
	RnVector3 n = planes[pair[0].face].normal, twin = planes[pair[1].face].normal;

	if ( frame )
	{
		start = frame->TransformPoint( start );
		end = frame->TransformPoint( end );
		n = frame->orientation.Rotate( n );
		twin = frame->orientation.Rotate( twin );
	}

	return { end, end - start, n, twin };
}

void rnQueryEdgeDirections( RnEdgeQuery& out, RnTransform const& a, RnCapsule const& capsule, RnTransform const& b, RnHull const* hull )
{
	RnTransform frame = RnGeometryMath::RelativeTransform( a, b );
	RnVector3 start = frame.TransformPoint( capsule.endpoints[0] );
	RnVector3 end = frame.TransformPoint( capsule.endpoints[1] );
	RnVector3 direction = end - start;
	RnVector3 center{ (start.x + end.x)*0.5f, (start.y + end.y)*0.5f, (start.z + end.z)*0.5f };
	out = { -1, -1, -FLT_MAX };

	for ( int i = 0; i < hull->edgeCount; i += 2 )
	{
		Edge edge = ReadEdge( hull, i );

		if ( !rnIsMinkowskiFace( edge.normal, edge.twinNormal, direction ) )
			continue;

		float separation = rnProject( edge.point, edge.direction, hull->centroid, end, direction, center );

		if ( separation > out.separation )
			out = { 0, i, separation };
	}
}

void rnQueryEdgeDirections( RnEdgeQuery& out, RnTransform const& a, RnHull const* hullA, RnTransform const& b, RnHull const* hullB )
{
	RnTransform frame = RnGeometryMath::RelativeTransform( a, b );
	out = { -1, -1, -FLT_MAX };

	for ( int i = 0; i < hullA->edgeCount; i += 2 )
	{
		Edge first = ReadEdge( hullA, i, &frame );

		for ( int j = 0; j < hullB->edgeCount; j += 2 )
		{
			Edge second = ReadEdge( hullB, j );

			if ( !rnIsMinkowskiFace( first.normal, first.twinNormal, first.direction,
				second.normal, second.twinNormal, -second.direction ) )
				continue;

			float separation = rnProject( second.point, second.direction, hullB->centroid,
				first.point, first.direction, hullA->centroid );

			if ( separation > out.separation )
				out = { i, j, separation };
		}
	}
}

RnFaceQuery rnTestFace( RnTransform const& a, RnHull const* hullA, RnTransform const& b, RnHull const* hullB, int face )
{
	RnPlane3 plane = RnGeometryMath::TransformPlane( RnGeometryMath::RelativeTransform( a, b ), hullA->planes.Get()[face] );
	int vertex;
	float separation = ProjectHull( plane, hullB, vertex );
	return { face, vertex, separation };
}

bool rnTestEdges( RnEdgeQuery& query, RnTransform const& a, RnHull const* hullA, RnTransform const& b, RnHull const* hullB )
{
	RnTransform frame = RnGeometryMath::RelativeTransform( a, b );
	Edge first = ReadEdge( hullA, query.edgeA, &frame );
	Edge second = ReadEdge( hullB, query.edgeB );

	if ( !rnIsMinkowskiFace( first.normal, first.twinNormal, first.direction,
		second.normal, second.twinNormal, -second.direction ) )
		return false;

	query.separation = rnProject( first.point, first.direction, frame.TransformPoint( hullA->centroid ),
		second.point, second.direction, hullB->centroid );

	return true;
}
