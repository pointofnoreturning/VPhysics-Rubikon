//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#include "rubikon/serialize.h"
#include "rubikon/rncommon.h"
#include "rubikon/rnmath.inl"
#include "../quickhull/qhConvex.h"
#include <climits>
#include <algorithm>
#include <cmath>
#include <cstring>

void RnHull::Scale( float factor )
{
	if ( factor == 1.0f )
		return;

	bounds.mins *= factor;
	bounds.maxs *= factor;
	centroid *= factor;
	float cubic = factor * factor * factor;
	volume *= cubic;
	float fifth = cubic * factor * factor;

	for ( float& element : inertia )
		element *= fifth;

	for ( int i = 0; i < vertexCount; ++i )
		vertices.Get()[i] = vertices.Get()[i] * factor;

	for ( int i = 0; i < faceCount; ++i )
		planes.Get()[i].distance *= factor;
}

int RnHull::FindSupportVertex( RnVector3 const& direction ) const
{
	int index = -1;
	float best = -FLT_MAX;

	for ( int i = 0; i < vertexCount; ++i )
	{
		float projection = vertices.Get()[i].Dot( direction );

		if ( projection > best )
		{
			best = projection;
			index = i;
		}
	}

	return index;
}

int RnHull::FindSupportFace( RnVector3 const& direction ) const
{
	int index = -1;
	float best = -FLT_MAX;

	for ( int i = 0; i < faceCount; ++i )
	{
		float projection = planes.Get()[i].normal.Dot( direction );

		if ( projection > best )
		{
			best = projection;
			index = i;
		}
	}

	return index;
}

struct HullLayout
{
	HullLayout( unsigned vertexCount, unsigned edgeCount, unsigned faceCount )
	{
		vertices = ( sizeof( RnHull ) + vertexCount + 3u ) & ~3u;
		edges = vertices + vertexCount * sizeof( RnVector3 );
		faceEdges = edges + edgeCount * sizeof( RnHull::HalfEdge );
		planes = ( faceEdges + faceCount + 3u ) & ~3u;
		size = ( planes + faceCount * sizeof( RnPlane3 ) + 15u ) & ~15u;
	}

	unsigned vertices, edges, faceEdges, planes, size;
};

int RnHull::GetSize() const
{
	return HullLayout( vertexCount, edgeCount, faceCount ).size;
}

bool RnHull::IsConsistent() const
{
	if ( ( vertices.bytes & 3 ) || ( planes.bytes & 3 ) )
		return false;

	if ( vertexCount - edgeCount / 2 + faceCount != 2 )
		return false;

	// Bound traversal in case an edge index is invalid.
	const HalfEdge* links = edges.Get();

	if ( vertexCount < 0 || edgeCount < 0 || faceCount < 0 || ( edgeCount & 1 ) )
		return false;

	if ( ( vertexCount && !vertexEdges.Get() ) || ( edgeCount && !links ) ||
	     ( faceCount && ( !faceEdges.Get() || !planes.Get() ) ) )
		return false;

	for ( int i = 0; i < vertexCount; ++i )
	{
		int outgoing = vertexEdges.Get()[i];
		if ( outgoing >= edgeCount || links[outgoing].origin != i )
			return false;
	}

	for ( int i = 0; i < edgeCount; i += 2 )
		if ( links[i].twin != i + 1 || links[i + 1].twin != i )
			return false;

	for ( int i = 0; i < faceCount; ++i )
	{
		const RnPlane3& plane = planes.Get()[i];

		if ( plane.normal.Dot( centroid ) - plane.distance >= 0.0f )
			return false;

		int first = faceEdges.Get()[i];
		int current = first;
		int visited = 0;
		do
		{
			if ( current >= edgeCount || ++visited > edgeCount )
				return false;

			const HalfEdge& edge = links[current];

			if ( edge.face != i || edge.next >= edgeCount )
				return false;

			const HalfEdge& twin = links[edge.twin];

			if ( twin.twin != current || links[edge.next].origin != twin.origin )
				return false;

			current = edge.next;
		} while ( current != first );
	}

	return true;
}

static RnVector3 ToRn( qhVector3 v )
{
	return { v.X, v.Y, v.Z };
}

template <class T>
static std::uint8_t IndexOf( const qhArray<T*> &items, T *item )
{
	return static_cast<std::uint8_t>( std::find( items.begin(), items.end(), item ) - items.begin() );
}

static RnHull *BuildHull( const qhArray<qhVector3> &points )
{
	qhConvex convex;
	convex.Construct( points, 40 );

	if ( !convex.IsConsistent() )
		return nullptr;

	qhArray<qhVertex*> vertices;
	qhArray<qhFace*> faces;
	qhArray<qhHalfEdge*> edges;

	for ( qhVertex* v = convex.Vertices.Next; v != &convex.Vertices; v = v->Next )
		vertices.PushBack( v );

	for ( qhFace* f = convex.Faces.Next; f != &convex.Faces; f = f->Next )
	{
		faces.PushBack( f );
		qhHalfEdge* e = f->Edge;
		do
		{
			edges.PushBack( e );
			e = e->Next;
		} while ( e != f->Edge );
	}

	if ( vertices.Size() > 256 || edges.Size() > 256 || faces.Size() > 256 )
		return nullptr;

	// Swap each twin into the adjacent slot. The displaced edge stays in the work list.
	for ( int i = 0; i < edges.Size(); i += 2 )
	{
		qhHalfEdge* twin = edges[i]->Twin;
		qhHalfEdge** slot = std::find( edges.begin() + i + 1, edges.end(), twin );

		if ( slot == edges.end() )
			return nullptr;

		std::swap( edges[i + 1], *slot );
	}

	RnHull* hull = rnAllocateHull( vertices.Size(), edges.Size(), faces.Size() );
	if ( !hull ) return nullptr;
	qhBounds3 bounds = convex.ComputeBounds();
	qhMass mass = convex.ComputeMass( 1.0f );
	hull->bounds = { ToRn( bounds.Min ), ToRn( bounds.Max ) };
	hull->volume = mass.Weight;
	hull->centroid = ToRn( mass.Center );
	std::memcpy( hull->inertia, &mass.Inertia, sizeof( hull->inertia ) );

	for ( int i = 0; i < vertices.Size(); ++i )
		hull->vertices.Get()[i] = ToRn( vertices[i]->Position );

	for ( int i = 0; i < edges.Size(); ++i )
	{
		qhHalfEdge* edge = edges[i];
		std::uint8_t origin = IndexOf( vertices, edge->Origin );
		hull->edges.Get()[i] = { IndexOf( edges, edge->Next ), static_cast<std::uint8_t>( i ^ 1 ),
		                         origin, IndexOf( faces, edge->Face ) };
		hull->vertexEdges.Get()[origin] = static_cast<std::uint8_t>( i );
	}

	for ( int i = 0; i < faces.Size(); ++i )
	{
		qhPlane& plane = faces[i]->Plane;
		hull->faceEdges.Get()[i] = IndexOf( edges, faces[i]->Edge );
		hull->planes.Get()[i] = { ToRn( plane.Normal ), plane.Offset };
	}

	return hull;
}

RnHull* rnCreateHull( int count, const RnVector3 *points )
{
	if ( !points || count < 4 )
		return nullptr;

	qhArray<qhVector3> input;
	input.Reserve( count );

	for ( int i = 0; i < count; ++i )
		input.PushBack( { points[i].x, points[i].y, points[i].z } );

	return BuildHull( input );
}

RnHull* rnCreateBox( const RnVector3 &halfExtents )
{
	return rnCreateBox( {}, halfExtents );
}

RnHull* rnCreateBox( const RnVector3 &center, const RnVector3 &halfExtents )
{
	auto [x, y, z] = center;
	auto [dx, dy, dz] = halfExtents;
	const RnVector3 corners[] = {
		{ x + dx, y + dy, z + dz }, { x - dx, y + dy, z + dz },
		{ x - dx, y - dy, z + dz }, { x + dx, y - dy, z + dz },
		{ x + dx, y + dy, z - dz }, { x - dx, y + dy, z - dz },
		{ x - dx, y - dy, z - dz }, { x + dx, y - dy, z - dz }
	};
	return rnCreateHull( 8, corners );
}

RnHull* rnCreateCylinder( float height, float radius, int sides )
{
	return rnCreateCone( height, radius, radius, sides );
}

RnHull* rnCreateCone( float height, float baseRadius, float topRadius, int sides )
{
	if ( sides < 3 || sides > INT_MAX / 2 )
		return nullptr;

	qhArray<qhVector3> points;
	points.Reserve( 2 * sides );

	float step = RnGeometryMath::TwoPi / sides;
	float angle = 0;

	for ( int i = 0; i < sides; ++i, angle += step )
	{
		float x = std::cos( angle ), z = std::sin( angle );
		points.PushBack( { baseRadius * x, 0, baseRadius * z } );
		points.PushBack( { topRadius * x, height, topRadius * z } );
	}

	return BuildHull( points );
}

RnHull* rnCreateConvex( float radius, int count )
{
	if ( count < 4 )
		return nullptr;

	// Fibonacci sphere with samples centered within equal-height bands.
	qhArray<qhVector3> points;
	points.Reserve( count );

	for ( int i = 0; i < count; ++i )
	{
		float angle = RnGeometryMath::TwoPi * i / std::numbers::phi_v<float>;
		float z = 1.0f - ( 2.0f * i + 1.0f ) / count;
		float r = std::sqrt( 1.0f - z * z ) * radius;
		points.PushBack( { r * std::cos( angle ), r * std::sin( angle ), radius * z } );
	}

	return BuildHull( points );
}

RnHull* rnCloneHull( RnHull const* source )
{
	if ( !source )
		return nullptr;

	int bytes = source->GetSize();
	void* copy = rnAlignedAlloc( bytes, 16 );
	return static_cast<RnHull*>( std::memcpy( copy, source, bytes ) );
}

void rnDestroyHull( RnHull* hull )
{
	rnAlignedFree( hull );
}

RnTriangleHull::RnTriangleHull( RnVector3 const& a, RnVector3 const& b, RnVector3 const& c )
	: hull{}
	, vertexEdges{ 0, 2, 4 }
	, vertices{ a, b, c }
	, edges{ { 2, 1, 0, 0 }, { 5, 0, 1, 1 }, { 4, 3, 1, 0 },
	         { 1, 2, 2, 1 }, { 0, 5, 2, 0 }, { 3, 4, 0, 1 } }
	, faceEdges{ 0, 1 }
{
	hull.vertexCount = 3;
	hull.edgeCount = 6;
	hull.faceCount = 2;
	hull.vertexEdges.bytes = 40;
	hull.vertices.bytes = 40;
	hull.edges.bytes = 68;
	hull.faceEdges.bytes = 84;
	hull.planes.bytes = 84;

	hull.bounds.mins = { std::min( a.x, std::min( b.x, c.x ) ),
	                     std::min( a.y, std::min( b.y, c.y ) ),
	                     std::min( a.z, std::min( b.z, c.z ) ) };
	hull.bounds.maxs = { std::max( a.x, std::max( b.x, c.x ) ),
	                     std::max( a.y, std::max( b.y, c.y ) ),
	                     std::max( a.z, std::max( b.z, c.z ) ) };
	hull.centroid = { ( a.x + b.x + c.x ) / 3, ( a.y + b.y + c.y ) / 3, ( a.z + b.z + c.z ) / 3 };

	const RnVector3 normal = (b - a).Cross( c - a ).UnitOr( {} );
	float distance = normal.Dot( hull.centroid );
	planes[0] = { normal, distance };
	planes[1] = { { -normal.x, -normal.y, -normal.z }, -distance };
}

RnHull* rnAllocateHull( int vertexCount, int edgeCount, int faceCount )
{
	HullLayout layout( vertexCount, edgeCount, faceCount );
	void *memory = rnAlignedAlloc( layout.size, 16 );

	if ( !memory )
		return nullptr;

	std::memset( memory, 0, layout.size );
	RnHull* hull = new ( memory ) RnHull{};
	hull->vertexCount = vertexCount;
	hull->edgeCount = edgeCount;
	hull->faceCount = faceCount;
	hull->vertexEdges.bytes = sizeof( RnHull ) - offsetof( RnHull, vertexEdges );
	hull->vertices.bytes = layout.vertices - offsetof( RnHull, vertices );
	hull->edges.bytes = layout.edges - offsetof( RnHull, edges );
	hull->faceEdges.bytes = layout.faceEdges - offsetof( RnHull, faceEdges );
	hull->planes.bytes = layout.planes - offsetof( RnHull, planes );
	return hull;
}
