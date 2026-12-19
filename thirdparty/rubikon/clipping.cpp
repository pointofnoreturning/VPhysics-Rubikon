//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#include "clipping.h"
#include "rubikon/rnmath.inl"
#include <algorithm>
#include <cfloat>
#include <cmath>

using ClipArray = RnArray<RnClipVertex>;
using Type = RnFeatureType;

static float Distance( RnPlane3 const& plane, RnVector3 point )
{
	return plane.normal.Dot( point ) - plane.distance;
}

RnFeaturePair rnMakePair( Type inType, int inIndex, Type outType, int outIndex )
{
	return { inType, static_cast<std::uint8_t>( inIndex ), outType, static_cast<std::uint8_t>( outIndex ) };
}

RnFeaturePair rnFlipPair( RnFeaturePair pair )
{
	return rnMakePair( Type( 1 - int( pair.outType ) ), pair.outIndex,
		Type( 1 - int( pair.inType ) ), pair.inIndex );
}

bool rnClipSegment( RnClipVertex* segment, RnPlane3 const& plane )
{
	RnClipVertex a = segment[0], b = segment[1];
	float da = Distance( plane, a.position ), db = Distance( plane, b.position );
	if ( da <= 0 && db <= 0 )
		return true;

	if ( da > 0 && db > 0 )
		return false;

	if ( da > 0 )
		segment[0] = b;

	if ( da * db >= 0 )
		return false;

	// The retained endpoint comes first. Only position and feature change at slot 1.
	float t = da / (da - db);
	segment[1].position = a.position.Lerp( b.position, t );
	segment[1].feature = da > 0 ? a.feature : b.feature;
	return true;
}

void rnBuildSegment( RnClipVertex* segment, RnCapsule const& capsule )
{
	for ( int i = 0; i < 2; ++i )
		segment[i] = { capsule.endpoints[i], 0, rnMakePair( Type::Reference, i, Type::Reference, i ) };
}

void rnBuildSegment( RnClipVertex* segment, RnTransform const& frame, RnCapsule const& capsule )
{
	rnBuildSegment( segment, capsule );

	for ( int i = 0; i < 2; ++i )
		segment[i].position = frame.TransformPoint( segment[i].position );
}

bool rnClipSegment( RnClipVertex* segment, RnTransform const& frame, RnHull const* hull, int face )
{
	RnVector3 normal = frame.orientation.Rotate( hull->planes.Get()[face].normal );
	const RnHull::HalfEdge* edges = hull->edges.Get();
	const RnVector3* vertices = hull->vertices.Get();
	int first = hull->faceEdges.Get()[face];
	int edge = first;
	do
	{
		RnVector3 a = frame.TransformPoint( vertices[edges[edge].origin] );
		edge = edges[edge].next;
		RnVector3 b = frame.TransformPoint( vertices[edges[edge].origin] );
		RnVector3 side = (b - a).Unit().Cross( normal );

		if ( !rnClipSegment( segment, { side, a.Dot( side ) } ) )
			return false;
	} while ( edge != first );
	return true;
}

void rnBuildPolygon( ClipArray& out, RnTransform const& frame, RnHull const* hull, int face, RnPlane3 const& reference )
{
	const RnHull::HalfEdge* edges = hull->edges.Get();
	int first = hull->faceEdges.Get()[face];
	int edge = first;
	do
	{
		int previous = edge;
		edge = edges[edge].next;
		RnVector3 point = frame.TransformPoint( hull->vertices.Get()[edges[edge].origin] );
		out.PushBack( { point, Distance( reference, point ), rnMakePair( Type::Incident, previous, Type::Incident, edge ) } );
	} while ( edge != first );
}

void rnClipPolygon( ClipArray& out, ClipArray const& input, RnPlane3 const& side, int edge, RnPlane3 const& reference )
{
	out.clear();

	if ( input.first == input.last )
		return;

	RnClipVertex previous = input.last[-1];
	float d0 = Distance( side, previous.position );

	for ( RnClipVertex* current = input.first; current != input.last; ++current )
	{
		float d1 = Distance( side, current->position );

		if ( (d0 > 0) != (d1 > 0) )
		{
			RnVector3 point = previous.position + (current->position - previous.position) * (d0 / (d0 - d1));
			RnFeaturePair feature = d0 > 0
				? rnMakePair( Type::Reference, edge, previous.feature.outType, previous.feature.outIndex )
				: rnMakePair( current->feature.inType, current->feature.inIndex, Type::Reference, edge );

			out.PushBack( { point, Distance( reference, point ), feature } );
		}

		if ( d1 <= 0 )
			out.PushBack( *current );

		previous = *current;
		d0 = d1;
	}
}

// Keep the first maximum. Swapping the entire vertex preserves contact features.
template <class Score>
static float SelectVertex( RnClipVertex* first, RnClipVertex* end, Score score )
{
	float best = -FLT_MAX;
	RnClipVertex* selected = first;

	for ( RnClipVertex* it = first; it != end; ++it )
	{
		float value = score( it->position );

		if ( value > best )
		{
			best = value;
			selected = it;
		}
	}

	if ( first != end )
		std::swap( *first, *selected );

	return best;
}

static float Area( RnVector3 a, RnVector3 b, RnVector3 point, RnVector3 normal )
{
	return (a - point).Cross( b - point ).Dot( normal );
}

void rnCullPolygon( ClipArray& polygon, RnPlane3 const& plane, bool flip, float maxDistance )
{
	RnClipVertex* p = polygon.first;

	for ( RnClipVertex* it = polygon.last; it != p; )
	{
		--it;

		if ( it->distance > maxDistance )
			*it = *--polygon.last;
		else
			it->position -= plane.normal * it->distance;
	}

	if ( p == polygon.last )
		return;

	// Rotate a tangent by 15 degrees to choose the first support point.
	RnVector3 n = flip ? -plane.normal : plane.normal;
	RnVector3 tangent = (std::abs( n.x ) < RnGeometryMath::TangentAxisThreshold
		? RnVector3{ 0,n.z,-n.y }
		: RnVector3{ n.y,-n.x,0 }).Unit();
	// Rotate by 15 degrees using the sine and cosine of the half angle.
	RnVector3 axis = n * RnGeometryMath::SinHalfContactAngle;
	RnVector3 direction = RnQuaternion{ axis.x, axis.y, axis.z, RnGeometryMath::CosHalfContactAngle }.Rotate( tangent );
	SelectVertex( p, polygon.last, [&]( RnVector3 v ) { return v.Dot( direction ); } );

	RnVector3 a = p[0].position;
	float span = SelectVertex( p + 1, polygon.last, [&]( RnVector3 v ) {
		RnVector3 delta = a - v;
		return delta.Length();
	} );

	if ( span < RnGeometryMath::LinearSlop )
	{
		polygon.last = p + 1;
		return;
	}

	RnVector3 b = p[1].position;
	float threshold = RnGeometryMath::LinearSlop * (span + span);
	float area = SelectVertex( p + 2, polygon.last, [&]( RnVector3 v ) {
		return std::abs( Area( a, b, v, plane.normal ) );
	} );

	if ( area < threshold )
	{
		polygon.last = p + 2;
		return;
	}

	RnVector3 c = p[2].position;
	RnVector3 normal = (a - c).Cross( b - c ).Unit();
	// The fourth point must extend the triangle across at least one edge.
	float extension = SelectVertex( p + 3, polygon.last, [&]( RnVector3 v ) {
		return -std::min( { Area( a, b, v, normal ), Area( b, c, v, normal ), Area( c, a, v, normal ) } );
	} );
	polygon.last = p + (extension >= threshold ? 4 : 3);
}
