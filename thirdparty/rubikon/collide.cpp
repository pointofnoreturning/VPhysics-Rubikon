//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#include "rubikon/collide.h"
#include "contactgeometry.h"
#include "rubikon/rncommon.h"
#include "clipping.h"
#include "rubikon/geometry.inl"
#include "geometry.h"

using Hull = RnHull const*;
using Cache = RnSATCache;
using RnGeometryMath::HullRadius;
constexpr float Margin = 2 * HullRadius;
constexpr float Tolerance = RnGeometryMath::LinearSlop / 2;

static void Single( RnManifold& m, RnTransform const& a, RnVector3 pa, RnTransform const& b, RnVector3 pb, RnVector3 normal, int triangle )
{
	RnManifold old = m;
	RnContactGeometry::Begin( m, old, pa, normal );
	RnContactGeometry::AddPoint( m, a, pa, b, pb, triangle, 0, old.pointCount == 1 ? old.points[0].normalImpulse : -1 );
}

struct CollideSegment
{
	RnVector3 start, direction;
};

static CollideSegment WorldEdge( RnTransform const& t, Hull hull, int edge )
{
	const RnHull::HalfEdge* edges = hull->edges.Get();
	const RnVector3* vertices = hull->vertices.Get();
	RnVector3 start = t.TransformPoint( vertices[edges[edge].origin] );
	RnVector3 end = t.TransformPoint( vertices[edges[edges[edge].twin].origin] );
	return { start, end - start };
}

float rnDeepestPointSeparation( RnTransform const& a, RnTransform const& b, RnManifold const& m )
{
	float deepest = FLT_MAX;

	for ( int i = 0; i < m.pointCount; ++i )
	{
		const RnManifoldPoint& p = m.points[i];
		RnVector3 delta = b.TransformPoint( p.localPointB ) - a.TransformPoint( p.localPointA );
		deepest = std::min( deepest, m.normal.Dot( delta ) );
	}

	return deepest;
}

bool rnBuildEdgeContact( RnManifold& m, RnTransform const& a, Hull ha, RnTransform const& b, Hull hb, RnEdgeQuery const& q, Cache& cache, int triangle )
{
	if ( q.IsValid() )
	{
		CollideSegment x = WorldEdge( a, ha, q.edgeA );
		CollideSegment y = WorldEdge( b, hb, q.edgeB );
		RnClosestApproachResult r;
		rnClosestApproachLines( r, x.start, x.direction, y.start, y.direction );

		if ( r.IsNormalized() )
		{
			RnVector3 n = x.direction.Cross( y.direction ).Unit();

			if ( n.Dot( x.start - a.TransformPoint( ha->centroid ) ) < 0 )
				n = -n;

			Single( m, a, r.pointA, b, r.pointB, n, triangle );
			cache = { Cache::Edges, q.edgeA, q.edgeB, q.separation };
			return true;
		}
	}

	RnContactGeometry::Reset( m );
	cache.kind = Cache::Empty;
	cache.separation = 0;
	return false;
}

RnVector3 rnPolygonCenter( RnArray<RnClipVertex> const& polygon )
{
	RnVector3 sum{};

	for ( RnClipVertex* p = polygon.first; p != polygon.last; ++p )
		sum += p->position;

	return polygon.first == polygon.last ? sum : sum / float( polygon.last - polygon.first );
}

// Walk the support vertex ring and choose the edge most parallel to the reference plane.
static int IncidentFace( Hull hull, int vertex, RnVector3 n )
{
	const RnHull::HalfEdge* edges = hull->edges.Get();
	const RnVector3* vertices = hull->vertices.Get();
	int first = hull->vertexEdges.Get()[vertex];
	int edge = first, best = first;
	float minimum = FLT_MAX;
	do
	{
		const RnHull::HalfEdge& twin = edges[edges[edge].twin];
		RnVector3 direction = (vertices[twin.origin] - vertices[vertex]).Unit();
		float score = std::abs( direction.Dot( n ) );

		if ( score < minimum )
		{
			best = edge;
			minimum = score;
		}

		edge = twin.next;
	} while ( edge != first );

	int f = edges[best].face, g = edges[edges[best].twin].face;
	const RnPlane3* planes = hull->planes.Get();
	return planes[g].normal.Dot( n ) <= planes[f].normal.Dot( n ) ? g : f;
}

static bool Face( RnManifold& m, RnTransform const& a, Hull ha, int face, RnTransform const& b, Hull hb, int vertex, bool flip, int triangle )
{
	RnPlane3 plane = RnGeometryMath::TransformPlane( a, ha->planes.Get()[face] );
	RnVector3 local = b.InverseRotate( plane.normal );
	int incident = vertex < 0 ? hb->FindSupportFace( -local ) : IncidentFace( hb, vertex, local );
	RnStackArray<RnClipVertex, 128> buffers[2];
	RnStackArray<RnClipVertex, 128>* input = &buffers[0];
	RnStackArray<RnClipVertex, 128>* output = &buffers[1];
	rnBuildPolygon( *input, b, hb, incident, plane );

	int first = ha->faceEdges.Get()[face];
	int edge = first;
	do
	{
		CollideSegment segment = WorldEdge( a, ha, edge );
		RnVector3 side = segment.direction.Unit().Cross( plane.normal );
		rnClipPolygon( *output, *input, { side, side.Dot( segment.start ) + Margin }, edge, plane );
		std::swap( input, output );
		edge = ha->edges.Get()[edge].next;
	} while ( edge != first && input->last - input->first > 2 );
	rnCullPolygon( *input, plane, flip, Margin );

	if ( input->first == input->last )
	{
		RnContactGeometry::Reset( m );
		return false;
	}

	RnManifold old = m;
	RnContactGeometry::Begin( m, old, rnPolygonCenter( *input ), flip ? -plane.normal : plane.normal );

	for ( RnClipVertex* p = input->first; p != input->last; ++p )
	{
		RnVector3 other = p->position + plane.normal * p->distance;
		unsigned key = RnContactGeometry::Key( flip ? rnFlipPair( p->feature ) : p->feature );
		float impulse = rnFindImpulse( old, key );

		if ( flip )
			RnContactGeometry::AddPoint( m, b, other, a, p->position, triangle, key, impulse );
		else
			RnContactGeometry::AddPoint( m, a, p->position, b, other, triangle, key, impulse );
	}

	return true;
}

void rnBuildFaceContact( RnManifold& m, RnTransform const& a, Hull ha, int face, RnTransform const& b, Hull hb, bool flip, int triangle )
{
	Face( m, a, ha, face, b, hb, -1, flip, triangle );
}

bool rnBuildFaceContact( RnManifold& m, RnTransform const& a, RnCapsule const& capsule, RnTransform const& b, Hull hb, RnFaceQuery const& q, int triangle )
{
	RnClipVertex segment[2];
	rnBuildSegment( segment, a, capsule );

	if ( rnClipSegment( segment, b, hb, q.face ) )
	{
		RnPlane3 plane = RnGeometryMath::TransformPlane( b, hb->planes.Get()[q.face] );
		RnVector3 n = -plane.normal;

		for ( RnClipVertex& p : segment )
			p.distance = plane.normal.Dot( p.position ) - plane.distance;

		if ( std::min( segment[0].distance, segment[1].distance ) - capsule.radius <= HullRadius )
		{
			RnManifold old = m;
			RnVector3 offset = n * capsule.radius;
			RnContactGeometry::Begin( m, old, (segment[0].position + offset + (segment[1].position + offset)) * 0.5f, n );

			for ( const RnClipVertex& p : segment )
			{
				if ( p.distance > capsule.radius + HullRadius )
					continue;

				unsigned key = RnContactGeometry::Key( p.feature );
				RnContactGeometry::AddPoint( m, a, p.position + offset, b, p.position + n * p.distance,
					triangle, key, rnFindImpulse( old, key ) );
			}

			return true;
		}
	}

	RnContactGeometry::Reset( m );
	return false;
}

bool rnBuildFaceContact( RnManifold& m, RnTransform const& a, Hull ha, RnTransform const& b, Hull hb, RnFaceQuery const& q, bool flip, Cache& cache, int triangle )
{
	if ( !q.IsValid() )
	{
		RnContactGeometry::Reset( m );
		cache = {};
		return false;
	}

	if ( !Face( m, a, ha, q.face, b, hb, q.vertex, flip, triangle ) )
	{
		cache.kind = Cache::Empty;
		cache.separation = 0;
		return false;
	}

	cache = { flip ? Cache::FaceB : Cache::FaceA, q.face, q.vertex, q.separation };
	return true;
}

void rnCollide( RnManifold& m, RnTransform const& a, RnCapsule const& capsule, RnTransform const& b, Hull hb, int triangle )
{
	RnFaceQuery face;
	RnEdgeQuery edge;
	rnQueryFaceDirections( face, a, capsule, b, hb );

	float limit = capsule.radius + HullRadius;

	if ( face.separation > limit )
		return RnContactGeometry::Reset( m );

	rnQueryEdgeDirections( edge, a, capsule, b, hb );

	if ( edge.separation > limit )
		return RnContactGeometry::Reset( m );

	RnManifold old = m;
	rnBuildFaceContact( m, a, capsule, b, hb, face, triangle );

	float depth = m.pointCount > 1
		? rnDeepestPointSeparation( a, b, m )
		: face.separation - capsule.radius;

	if ( !edge.IsValid() || ( m.pointCount && edge.separation - capsule.radius - HullRadius <=
		0.98f * ( depth - HullRadius ) + Tolerance ) )
		return;

	RnVector3 start = a.TransformPoint( capsule.endpoints[0] );
	RnVector3 direction = a.TransformPoint( capsule.endpoints[1] ) - start;
	CollideSegment y = WorldEdge( b, hb, edge.edgeB );
	RnClosestApproachResult r;
	rnClosestApproachLines( r, start, direction, y.start, y.direction );

	if ( r.IsNormalized() )
	{
		RnVector3 n = direction.Cross( y.direction ).Unit();

		if ( n.Dot( y.start - b.TransformPoint( hb->centroid ) ) > 0 )
			n = -n;

		m = old;
		Single( m, a, r.pointA + n * capsule.radius, b, r.pointB, n, triangle );
	}
}

static bool TryCache( RnManifold& m, RnTransform const& a, Hull ha, RnTransform const& b, Hull hb, Cache& cache, int triangle )
{
	bool flip = cache.kind == Cache::FaceB;
	RnFaceQuery face{};
	RnEdgeQuery edge{ cache.first, cache.second, 0 };
	float separation;

	if ( cache.kind == Cache::Edges )
	{
		if ( !rnTestEdges( edge, a, ha, b, hb ) )
			return false;

		separation = edge.separation;
	}
	else if ( flip || cache.kind == Cache::FaceA )
	{
		face = flip
			? rnTestFace( b, hb, a, ha, cache.first )
			: rnTestFace( a, ha, b, hb, cache.first );
		separation = face.separation;
	}
	else
	{
		return false;
	}

	if ( separation > Margin )
	{
		RnContactGeometry::Reset( m );

		if ( cache.kind != Cache::Edges )
			cache.second = face.vertex;

		cache.separation = separation;
		return true;
	}

	if ( cache.separation > Margin || std::abs( cache.separation - separation ) >= Tolerance )
		return false;

	if ( cache.kind == Cache::Edges )
		return rnBuildEdgeContact( m, a, ha, b, hb, edge, cache, triangle );

	return flip ? rnBuildFaceContact( m, b, hb, a, ha, face, true, cache, triangle )
	            : rnBuildFaceContact( m, a, ha, b, hb, face, false, cache, triangle );
}

void rnCollide( RnManifold& m, RnTransform const& a, Hull ha, RnTransform const& b, Hull hb, Cache& cache, int triangle )
{
	if ( TryCache( m, a, ha, b, hb, cache, triangle ) )
		return;

	RnFaceQuery x, y;
	RnEdgeQuery edge;
	rnQueryFaceDirections( x, a, ha, b, hb );

	if ( x.separation > Margin )
	{
		cache = { Cache::FaceA, x.face, x.vertex, x.separation };
		return RnContactGeometry::Reset( m );
	}

	rnQueryFaceDirections( y, b, hb, a, ha );

	if ( y.separation > Margin )
	{
		cache = { Cache::FaceB, y.face, y.vertex, y.separation };
		return RnContactGeometry::Reset( m );
	}

	rnQueryEdgeDirections( edge, a, ha, b, hb );

	if ( edge.separation > Margin )
	{
		cache = { Cache::Edges, edge.edgeA, edge.edgeB, edge.separation };
		return RnContactGeometry::Reset( m );
	}

	RnManifold old = m;

	if ( y.separation - Margin > 0.98f * ( x.separation - Margin ) + Tolerance )
		rnBuildFaceContact( m, b, hb, a, ha, y, true, cache, triangle );
	else
		rnBuildFaceContact( m, a, ha, b, hb, x, false, cache, triangle );

	float depth = m.pointCount > 1
		? rnDeepestPointSeparation( a, b, m )
		: std::max( x.separation, y.separation );

	if ( m.pointCount && edge.separation - Margin <= 0.9f * ( depth - Margin ) + Tolerance )
		return;

	// An unsuccessful edge trial restores the face manifold but leaves the cache invalid.
	RnManifold face = m;
	m = old;

	if ( !rnBuildEdgeContact( m, a, ha, b, hb, edge, cache, triangle ) )
		m = face;
}

void rnCollide( RnManifold& m, RnTransform const& a, Hull ha, RnGJKWitness wa, RnTransform const& b, Hull hb, RnGJKWitness wb, RnGJKQuery const& q, int triangle )
{
	RnVector3 n = (q.pointB - q.pointA).Unit();
	auto selectFace = []( RnTransform const& frame, Hull hull, RnGJKWitness witness, RnVector3 direction ) {
		if ( witness.kind == RnGJKWitness::Face )
			return witness.index;

		int face = hull->FindSupportFace( frame.InverseRotate( direction ) );
		return face >= 0 && frame.orientation.Rotate( hull->planes.Get()[face].normal ).Dot( direction ) > 0.998f
			? face
			: -1;
	};
	int faceA = selectFace( a, ha, wa, n );
	if ( faceA >= 0 )
		return rnBuildFaceContact( m, a, ha, faceA, b, hb, false, triangle );

	int faceB = selectFace( b, hb, wb, -n );
	if ( faceB >= 0 )
		return rnBuildFaceContact( m, b, hb, faceB, a, ha, true, triangle );

	Single( m, a, q.pointA, b, q.pointB, n, triangle );
}
