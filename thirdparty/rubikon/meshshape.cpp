//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#include "rubikon/meshshape.h"
#include "rubikon/geometry.inl"
#include "querysimd.inl"
#include <algorithm>
#include <cfloat>
#include <cmath>
#include <utility>

namespace simd = RnQuerySIMD;

// The triangle tests reject positive gaps, whereas node
// traversal requires nonpositive gaps on all three axes.
static bool TriangleOverlaps( simd::Vector a, simd::Vector b, simd::Vector c, simd::Vector half )
{
	using simd::Vector;
	simd::Bounds box = simd::TriangleBounds( a, b, c );
	Vector gap = simd::Max( simd::Sub( box.mins, half ),
	                         simd::Neg( simd::Add( box.maxs, half ) ) );
	if ( simd::AnyPositive( gap ) )
		return false;

	Vector ab = simd::Sub( b, a ), bc = simd::Sub( c, b ), ca = simd::Sub( a, c );
	Vector normal = simd::Cross( ab, bc );
	Vector distance = simd::Abs( simd::Dot( a, normal ) );
	if ( simd::AnyPositive( simd::Sub( distance, simd::Dot( simd::Abs(normal), half ) ) ) )
		return false;

	auto separated = [&]( Vector edge, Vector sum, Vector other ) {
		Vector d = simd::Sub( simd::Abs( simd::Cross(edge, sum) ), simd::Abs( simd::Cross(edge, other) ) );
		Vector radius = simd::Scale( simd::CrossExtent( edge, half ), 2 );
		return simd::AnyPositive( simd::Sub( d, radius ) );
	};
	return !separated( ab, simd::Add(a, c), ca ) && !separated( bc, simd::Add(a, b), ab )
	    && !separated( ca, simd::Add(b, c), bc );
}

template<class Accept, class Visit>
static void Traverse( const RnBVHNode* node, RnVector3 direction, const Accept& accept, const Visit& visit )
{
	if ( !node || !accept( *node ) )
		return;

	if ( node->IsLeaf() )
	{
		for ( unsigned i = 0; i < node->Value(); ++i )
			visit( node->firstTriangle + i );

		return;
	}

	const RnBVHNode* first = node + 1;
	const RnBVHNode* second = node + node->Value();
	float components[] = { direction.x, direction.y, direction.z };

	if ( components[node->packed & 3] <= 0 )
		std::swap( first, second );

	Traverse( first, direction, accept, visit );
	Traverse( second, direction, accept, visit );
}

float RnMeshShape::ComputeVolume() const
{
	return 0;
}

RnBounds3 RnMeshShape::ComputeBounds( const RnTransform& transform ) const
{
	return RnGeometryMath::TransformBounds( mesh->bounds, transform, RnGeometryMath::HullRadius );
}

RnVector3 RnMeshShape::ComputeCentroid( const RnTransform& transform ) const
{
	RnVector3 center = (mesh->bounds.mins + mesh->bounds.maxs) * 0.5f;
	return transform.TransformPoint( center );
}

float RnMeshShape::ComputeOrthographicArea( const RnVector3& ) const
{
	return 0;
}

// Shared body with ComputeOrthographicArea.
float RnMeshShape::GetMaxMotionRadius( const RnVector3& ) const
{
	return 0;
}

RnWaterDisplacement RnMeshShape::ComputeWaterDisplacement( const RnPlane3& ) const
{
	return {};
}

RnMassProperties RnMeshShape::ComputeMassProperties() const
{
	return {};
}

float RnMeshShape::GetMinMotionRadius() const
{
	return FLT_MAX;
}

RnShape::CastResult RnMeshShape::CastRay( const RnVector3& start, const RnVector3& end, float maxFraction ) const
{
	RnVector3 delta = end - start;
	simd::SweepBox ray( start, delta, {}, maxFraction );
	CastResult result;
	auto accept = [&]( const RnBVHNode& n ) { return ray.Intersects( simd::NodeBounds(n) ); };
	Traverse( mesh->nodes.Get(), delta, accept, [&]( int index ) {
		RnVector3 p[3];
		GetTriangle( p, index );
		using simd::Vector;
		Vector a = simd::Load(p[0]), b = simd::Load(p[1]), c = simd::Load(p[2]);
		auto edge = [&]( Vector u, Vector v ) {
			Vector midpoint = simd::Midpoint( u, v );
			return simd::Cross( simd::Sub(v, u), simd::Sub(midpoint, ray.start) );
		};

		Vector sides = simd::Dot3( edge(a, b), edge(b, c), edge(c, a), delta );
		if ( simd::AnyNegative( sides ) )
			return;

		Vector normal = simd::Cross( simd::Sub(b, a), simd::Sub(c, a) );
		Vector denominator = simd::Dot( normal, ray.delta );
		if ( simd::AnyNonNegative( denominator ) )
			return;

		Vector distance = simd::Dot( simd::Sub(a, ray.start), normal );
		Vector fraction = simd::Divide( distance, denominator );
		if ( simd::AnyNonPositive( fraction ) )
			return;

		float t = simd::MinFraction( fraction, 1 );
		if ( t < maxFraction )
		{
			maxFraction = t;
			ray.Clip( t );
			result = { t, start.Lerp( end, t ), simd::Store(normal).Unit(), index };
		}
	} );
	return result;
}

RnTOIProxy RnMeshShape::GetTOIProxy() const
{
	return { 0, nullptr, 0, nullptr };
}

RnGJKProxy RnMeshShape::GetGJKProxy() const
{
	return { 0, nullptr };
}

RnShape::CastResult RnMeshShape::CastShape( const RnTransform& start, const RnVector3& end, const RnGeometry& geometry,
                                           const RnBounds3& bounds, float maxFraction ) const
{
	RnVector3 center = (bounds.mins + bounds.maxs) * 0.5f;
	RnVector3 delta = end - start.position;
	simd::SweepBox sweep( center, delta, bounds.maxs - center, maxFraction );
	RnTransform identity{ {}, { 0, 0, 0, 1 } };
	RnTOIProxy moving( geometry.count, geometry.vertices, geometry.radius, nullptr );
	CastResult result;
	auto accept = [&]( const RnBVHNode& n ) { return sweep.Intersects( simd::NodeBounds(n) ); };
	Traverse( mesh->nodes.Get(), delta, accept, [&]( int index ) {
		RnVector3 p[3];
		GetTriangle( p, index );

		simd::Bounds box = simd::TriangleBounds( simd::Load(p[0]), simd::Load(p[1]), simd::Load(p[2]) );
		if ( !sweep.segment.Overlaps( sweep.Expand(box) ) )
			return;

		RnTOIProxy triangle( 3, p, 0, nullptr );

		RnTOIQuery hit = rnTOI( identity, {}, triangle, start, end, moving, maxFraction, 32 );
		if ( hit.time >= maxFraction )
			return;

		if ( hit.state == RnTOIQuery::Overlapped )
			result = { 0, {}, {}, -1 };
		else if ( hit.state == RnTOIQuery::Touching )
			result = { hit.time, hit.pointA, (hit.pointB - hit.pointA).Unit(), index };
		else
			return;

		maxFraction = hit.time;
		sweep.Clip( hit.time );
	} );
	return result;
}

void RnMeshShape::GetShapeBuffer( RnShapeBuffer& out ) const
{
	out.vertexCount = mesh->vertexCount;
	out.vertices.resize( out.vertexCount );

	for ( int i = 0; i < out.vertexCount; ++i )
		out.vertices[i] = mesh->vertices.Get()[i].position;

	out.triangleCount = mesh->triangleCount;
	out.triangles.clear();
	RnArray<std::pair<int,int>> edges;

	for ( int i = 0; i < out.triangleCount; ++i )
	{
		int (&indices)[3] = mesh->triangles.Get()[i].indices;
		out.triangles.Append( indices, indices+3 );

		for ( int j = 0; j < 3; ++j )
			edges.PushBack( std::minmax( indices[j], indices[(j+1)%3] ) );
	}

	std::sort( edges.begin(), edges.end() );
	edges.last = std::unique( edges.begin(), edges.end() );
	out.edgeCount = int( edges.size() );
	// Copy only edgeCount integers from the sorted pairs.
	for ( int i = 0; i < out.edgeCount; ++i )
		out.edges.PushBack( i%2 ? edges[i/2].second : edges[i/2].first );
}

RnMeshShape::RnMeshShape( RnBody* owner, RnBVH* value, const RnMaterial& mat, const RnFilter& mask )
	: RnShape( owner, RnShapeType{3}, mat, mask )
	, mesh( value )
{
}

void RnMeshShape::GetTriangle( RnVector3* out, int index ) const
{
	const RnBVH::Triangle& triangle = mesh->triangles.Get()[index];

	for ( int i = 0; i < 3; ++i )
		out[i] = mesh->vertices.Get()[triangle.indices[i]].position;
}

void RnMeshShape::GetTriangle( RnVector3* out, const RnTransform& transform, int index ) const
{
	GetTriangle( out, index );

	for ( int i = 0; i < 3; ++i )
		out[i] = transform.TransformPoint( out[i] );
}

void RnMeshShape::Query( RnArray<int>& out, const RnBounds3& bounds ) const
{
	out.clear();
	out.Reserve( 1024 );

	simd::Bounds query{ simd::Load(bounds.mins), simd::Load(bounds.maxs) };
	simd::Vector center = simd::Midpoint( query.mins, query.maxs );
	simd::Vector half = simd::Sub( query.maxs, center );
	auto accept = [&]( const RnBVHNode& n ) {
		return query.Overlaps( simd::NodeBounds(n) );
	};
	Traverse( mesh->nodes.Get(), { 1, 1, 1 }, accept, [&]( int index ) {
		RnVector3 p[3];
		GetTriangle( p, index );

		auto local = [&]( RnVector3 v ) { return simd::Sub( simd::Load(v), center ); };
		if ( TriangleOverlaps( local(p[0]), local(p[1]), local(p[2]), half ) )
			out.PushBack( index );
	} );
}

RnMeshShape::~RnMeshShape() = default;
