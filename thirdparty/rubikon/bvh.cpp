//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#include "rubikon/bvh.h"
#include "rubikon/geometry.inl"
#include "rubikon/rncommon.h"
#include <algorithm>
#include <cfloat>
#include <climits>
#include <cmath>
#include <cstring>
#include <new>
#include "rubikon/array.h"

using RnGeometryMath::Component;
using RnGeometryMath::Contains;

constexpr RnBounds3 empty = { { FLT_MAX, FLT_MAX, FLT_MAX }, { -FLT_MAX, -FLT_MAX, -FLT_MAX } };

static RnBounds3 Range( int count, const RnPrimitve* items )
{
	RnBounds3 result = empty;

	for ( int i = 0; i < count; ++i )
		result = RnGeometryMath::Merge( result, items[i].bounds );

	return result;
}

static int MeshSize( int nodes, int vertices, int triangles )
{
	long long bytes = 64 + 32LL * nodes + 16LL * vertices + 12LL * triangles;
	return bytes > INT_MAX - 15 ? 0 : ( int( bytes ) + 15 ) & ~15;
}

int RnBVHNode::GetHeight() const
{
	return IsLeaf() ? 0 : 1 + std::max( this[1].GetHeight(), this[Value()].GetHeight() );
}

void RnBVH::Scale( const RnVector3& scale )
{
	if ( scale.x == 1 && scale.y == 1 && scale.z == 1 )
		return;

	auto apply = [&]( RnVector3& v ) { v.x *= scale.x; v.y *= scale.y; v.z *= scale.z; };
	apply( bounds.mins );
	apply( bounds.maxs );

	for ( int i = 0; i < nodeCount; ++i )
	{
		apply( nodes.Get()[i].mins );
		apply( nodes.Get()[i].maxs );
	}

	for ( int i = 0; i < vertexCount; ++i )
		apply( vertices.Get()[i].position );
}

int RnBVH::GetSize() const
{
	return MeshSize( nodeCount, vertexCount, triangleCount );
}

bool RnBVH::IsConsistent() const
{
	const RnBVHNode* tree = nodes.Get();
	const RnBVH::Vertex* points = vertices.Get();
	const RnBVH::Triangle* faces = triangles.Get();

	if ( nodeCount <= 0 || vertexCount < 0 || triangleCount < 0 || !tree || !points || !faces ||
		 std::uintptr_t( tree ) % 64 || std::uintptr_t( points ) % 16 || std::uintptr_t( faces ) % 4 )
		return false;

	for ( int i = 0; i < triangleCount; ++i )
	{
		const int (&t)[3] = faces[i].indices;

		for ( int index : t )
			if ( index < 0 || index >= vertexCount )
				return false;

		if ( t[0] == t[1] || t[0] == t[2] || t[1] == t[2] )
			return false;

		RnVector3 a = points[t[0]].position;
		RnVector3 u = points[t[1]].position - a;
		RnVector3 v = points[t[2]].position - a;
		RnVector3 n = u.Cross( v );

		if ( n.LengthSquared() < RnGeometryMath::ZeroThreshold )
			return false;
	}

	RnArray<unsigned> stack{ 0 };

	while ( !stack.empty() )
	{
		unsigned i = stack.back();
		stack.pop_back();

		const RnBVHNode& node = tree[i];
		RnBounds3 box{ node.mins, node.maxs };

		if ( !node.IsLeaf() )
		{
			if ( node.Value() < 2 || node.Value() >= unsigned( nodeCount ) - i )
				return false;

			for ( unsigned child : { i + node.Value(), i + 1 } )
			{
				if ( !Contains( box, { tree[child].mins, tree[child].maxs } ) )
					return false;

				stack.PushBack( child );
			}

			continue;
		}

		if ( node.firstTriangle > unsigned( triangleCount ) || node.Value() > triangleCount - node.firstTriangle )
			return false;

		for ( unsigned j = 0; j < node.Value(); ++j )
			for ( int index : faces[node.firstTriangle + j].indices )
			{
				RnVector3 p = points[index].position;

				if ( !Contains( box, { p, p } ) )
					return false;
			}
	}

	return true;
}

RnSplit RnBVHBuilder::SplitOptimal( int count, RnPrimitve* items ) const
{
	RnBounds3 centers = empty;

	for ( int i = 0; i < count; ++i )
	{
		RnVector3 p = RnGeometryMath::BoundsCenter( items[i].bounds );
		centers = RnGeometryMath::Merge( centers, { p, p } );
	}

	RnSplit best{ -1, -1, empty, empty };
	float bestCost = FLT_MAX;
	int boundary = -1;
	auto binIndex = [&]( int axis, RnBounds3 box )
	{
		float low = Component( centers.mins, axis );
		float scale = (16 * (1 - FLT_EPSILON)) / ( Component( centers.maxs, axis ) - low );
		return std::clamp( int( ( Component( RnGeometryMath::BoundsCenter( box ), axis ) - low ) * scale ), 0, 15 );
	};

	for ( int axis = 0; axis < 3; ++axis )
	{
		if ( Component( centers.maxs - centers.mins, axis ) * 0.5f < RnGeometryMath::LinearSlop )
			continue;

		struct Bin
		{
			int size = 0;
			RnBounds3 box = empty;
		};
		Bin bins[16];

		for ( int i = 0; i < count; ++i )
		{
			Bin& bin = bins[binIndex( axis, items[i].bounds )];
			++bin.size;
			bin.box = RnGeometryMath::Merge( bin.box, items[i].bounds );
		}

		Bin left;

		for ( int cut = 0; cut < 15; ++cut )
		{
			left.size += bins[cut].size;
			left.box = RnGeometryMath::Merge( left.box, bins[cut].box );

			if ( !left.size || left.size == count )
				continue;

			RnBounds3 right = empty;

			for ( int j = cut + 1; j < 16; ++j )
				right = RnGeometryMath::Merge( right, bins[j].box );

			float cost = RnGeometryMath::SurfaceArea( left.box ) * left.size + RnGeometryMath::SurfaceArea( right ) * ( count - left.size );

			if ( cost < bestCost )
			{
				bestCost = cost;
				best = { axis, left.size, left.box, right };
				boundary = cut;
			}
		}
	}

	// The forward swap order also determines the triangle order within each leaf.
	if ( best.axis >= 0 )
	{
		int next = 0;

		for ( int i = 0; i < count; ++i )
			if ( binIndex( best.axis, items[i].bounds ) <= boundary )
				std::swap( items[next++], items[i] );
	}

	return best;
}

RnSplit RnBVHBuilder::SplitHalf( int count, RnPrimitve* items ) const
{
	int mid = count / 2;
	RnBounds3 left = Range( mid, items );
	RnBounds3 right = Range( count - mid, items + mid );
	RnBounds3 box = RnGeometryMath::Merge( left, right );
	RnVector3 d = box.maxs - box.mins;
	int axis = d.y > d.x ? 1 : 0;

	if ( d.z > Component( d, axis ) )
		axis = 2;

	return { axis, mid, left, right };
}

bool RnBVHBuilder::ValidateSplit( int count, RnPrimitve* items, const RnSplit& split ) const
{
	if ( split.axis < 0 || split.leftCount < 0 || split.leftCount > count )
		return false;

	for ( int i = 0; i < count; ++i )
		if ( !Contains( i < split.leftCount ? split.left : split.right, items[i].bounds ) )
			return false;

	return true;
}

int RnBVHBuilder::BuildTree( RnArray<RnBVHNode>& nodes, int count, RnPrimitve* items ) const
{
	int index = nodes.Count();
	nodes.emplace_back();

	if ( count > 4 )
	{
		RnSplit split = SplitOptimal( count, items );

		if ( split.axis < 0 && count > 8 )
			split = SplitHalf( count, items );

		if ( split.axis >= 0 )
		{
			BuildTree( nodes, split.leftCount, items );

			int right = BuildTree( nodes, count - split.leftCount, items + split.leftCount );
			RnBounds3 box = RnGeometryMath::Merge( split.left, split.right );
			unsigned packed = ( unsigned( right - index ) << 2 ) | split.axis;
			nodes[index] = { box.mins, packed, box.maxs, 0 };
			return index;
		}
	}

	RnBounds3 box = Range( count, items );
	nodes[index] = { box.mins, ( unsigned( count ) << 2 ) | 3, box.maxs, unsigned( items - base ) };
	return index;
}

int RnBVHBuilder::Run( RnArray<RnBVHNode>& nodes, int count, RnPrimitve* items )
{
	base = items;
	return BuildTree( nodes, count, items );
}

RnBVH* rnCreateBVH( int vertexCount, const RnVector3* vertices, int triangleCount, const int* indices )
{
	if ( vertexCount < 3 || !vertices || triangleCount <= 0 || !indices ||
		 !MeshSize( 1, vertexCount, triangleCount ) )
		return nullptr;

	RnArray<RnPrimitve> items( triangleCount );

	for ( int i = 0; i < triangleCount; ++i )
	{
		RnBounds3 box = empty;

		for ( int j = 0; j < 3; ++j )
		{
			int index = indices[3*i + j];
			if ( index < 0 || index >= vertexCount )
				return nullptr;

			RnVector3 p = vertices[index];
			box = RnGeometryMath::Merge( box, { p, p } );
		}

		items[i] = { i, box };
	}

	RnArray<RnBVHNode> nodes;
	nodes.Reserve( 2 * triangleCount - 1 );
	RnBVHBuilder builder;
	builder.Run( nodes, triangleCount, items.data() );

	RnBVH* mesh = rnAllocateBVH( nodes.Count(), vertexCount, triangleCount );
	if ( !mesh ) return nullptr;
	mesh->bounds = { nodes.first->mins, nodes.first->maxs };
	std::memcpy( mesh->nodes.Get(), nodes.first, sizeof( RnBVHNode ) * nodes.Count() );

	for ( int i = 0; i < vertexCount; ++i )
		new ( mesh->vertices.Get() + i ) RnBVH::Vertex{ vertices[i] };

	// Preorder construction assigns contiguous ranges in left-to-right leaf order.
	for ( int i = 0; i < triangleCount; ++i )
		std::memcpy( mesh->triangles.Get() + i, indices + 3 * items[i].triangle, sizeof( RnBVH::Triangle ) );

	return mesh;
}

static void AppendQuad( RnArray<int>& indices, int a, int b, int c, int d )
{
	indices.Append( { a, b, c, c, d, a } );
}

RnBVH* rnCreateGrid( int radius, float spacing, float height )
{
	// Even the triangle payload alone takes 96 * radius^2 bytes.
	if ( radius <= 0 || 1LL * radius * radius > INT_MAX / 96 )
		return nullptr;

	int width = 2 * radius + 1;
	int count = 8 * radius * radius;

	if ( !MeshSize( 1, width * width, count ) )
		return nullptr;

	RnArray<RnVector3> points;
	RnArray<int> indices;
	points.Reserve( width * width );
	indices.Reserve( 3 * count );

	for ( int x = -radius; x <= radius; ++x )
		for ( int z = -radius; z <= radius; ++z )
			points.PushBack( { x * spacing, height, z * spacing } );

	for ( int x = 0; x < width - 1; ++x )
		for ( int z = 0; z < width - 1; ++z )
		{
			int a = x * width + z;
			AppendQuad( indices, a, a + 1, a + width + 1, a + width );
		}

	return rnCreateBVH( width * width, points.data(), count, indices.data() );
}

RnBVH* rnCreateTorus( int rings, int segments, float majorRadius, float minorRadius )
{
	if ( rings <= 0 || segments <= 0 || 1LL * rings * segments > INT_MAX / 40 )
		return nullptr;
	int count = rings * segments;

	if ( !MeshSize( 1, count, 2 * count ) )
		return nullptr;

	RnArray<RnVector3> points;
	RnArray<int> indices;
	points.Reserve( count );
	indices.Reserve( 6 * count );

	for ( int i = 0; i < rings; ++i )
	{
		float angle = ( float( i ) / rings ) * RnGeometryMath::TwoPi;
		float radius = majorRadius + minorRadius * std::cos( angle );
		float z = minorRadius * std::sin( angle );
		int row = i * segments, next = ( i + 1 ) % rings * segments;

		for ( int j = 0; j < segments; ++j )
		{
			float theta = ( float( j ) / segments ) * RnGeometryMath::TwoPi;
			points.PushBack( { radius * std::cos( theta ), radius * std::sin( theta ), z } );

			int k = ( j + 1 ) % segments;
			AppendQuad( indices, row + j, row + k, next + k, next + j );
		}
	}

	return rnCreateBVH( count, points.data(), 2 * count, indices.data() );
}

RnBVH* rnCloneBVH( const RnBVH* source )
{
	if ( !source )
		return nullptr;

	int size = source->GetSize();
	void* storage = rnAlignedAlloc( size, 16 );
	return storage ? static_cast<RnBVH*>( std::memcpy( storage, source, size ) ) : nullptr;
}

void rnDestroyBVH( RnBVH* mesh )
{
	rnAlignedFree( mesh );
}

RnBVH* rnAllocateBVH( int nodeCount, int vertexCount, int triangleCount )
{
	int size = MeshSize( nodeCount, vertexCount, triangleCount );
	if ( !size )
		return nullptr;

	void* storage = rnAlignedAlloc( size, 64 );
	if ( !storage )
		return nullptr;

	RnBVH* mesh = new ( storage ) RnBVH{};
	mesh->nodeCount = nodeCount;
	mesh->vertexCount = vertexCount;
	mesh->triangleCount = triangleCount;
	int vertexStart = 64 + 32 * mesh->nodeCount;
	mesh->nodes.bytes = 64 - offsetof( RnBVH, nodes );
	mesh->vertices.bytes = vertexStart - offsetof( RnBVH, vertices );
	mesh->triangles.bytes = vertexStart + 16 * vertexCount - offsetof( RnBVH, triangles );
	return mesh;
}
