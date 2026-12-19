//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#include "rubikon/dynamictree.h"
#include "rubikon/vehiclebodies.h"
#include "rubikon/body.h"
#include "rubikon/geometry.inl"
#include "querysimd.inl"
#include "rubikon/shape.h"
#include "rubikon/world.h"
#include <algorithm>
#include <cstring>
#include <new>

using Node = RnDynamicTreeNode;
using Box = RnBounds3;

static void Refit( Node& n, const Node* nodes )
{
	const Node& a = nodes[n.child1];
	const Node& b = nodes[n.child2];
	n.mins = a.mins.Min( b.mins );
	n.maxs = a.maxs.Max( b.maxs );
	n.height = 1 + std::max( a.height, b.height );
}

// Descend the first child immediately and defer the second. The order is
// observable for query output and for hits with equal fractions.
enum class Step { Descend, Skip, Stop };

template<class Visit>
static void Traverse( const RnDynamicTree& tree, Visit visit )
{
	int i = tree.root;
	RnStackArray<int, 64> stack;

	while ( i >= 0 )
	{
		const Node& n = tree.pool.nodes[i];
		Step step = visit( i, n );
		if ( step == Step::Stop )
			break;

		if ( step == Step::Descend && !n.IsLeaf() )
		{
			stack.PushBack( n.child2 );
			i = n.child1;
		}
		else if ( !stack.empty() )
		{
			i = stack.back();
			stack.pop_back();
		}
		else
		{
			break;
		}
	}
}

RnDynamicTree::RnDynamicTree() = default;

int RnDynamicTree::GetHeight() const
{
	return root < 0 ? 0 : pool.nodes[root].height;
}

int RnDynamicTree::GetMaxBalance() const
{
	int maximum = 0;
	Traverse( *this, [&]( int, const Node& n )
	{
		if ( !n.IsLeaf() )
			maximum = std::max( maximum, std::abs( pool.nodes[n.child1].height - pool.nodes[n.child2].height ) );

		return Step::Descend;
	} );
	return maximum;
}

float RnDynamicTree::GetArea() const
{
	float sum = 0;
	Traverse( *this, [&]( int i, const Node& n )
	{
		if ( i != root && !n.IsLeaf() )
			sum += RnGeometryMath::SurfaceArea( n.Bounds() );

		return Step::Descend;
	} );
	return sum;
}

float RnDynamicTree::GetAreaRatio() const
{
	return root < 0 ? 0 : GetArea() / RnGeometryMath::SurfaceArea( GetBounds() );
}

RnBounds3 RnDynamicTree::GetBounds() const
{
	if ( root < 0 )
		return { { FLT_MAX, FLT_MAX, FLT_MAX }, { -FLT_MAX, -FLT_MAX, -FLT_MAX } };

	return pool.nodes[root].Bounds();
}

int RnDynamicTree::FindBestSibling( const Box& bounds ) const
{
	float leafArea = RnGeometryMath::SurfaceArea( bounds );
	int best = root;
	float bestCost = RnGeometryMath::SurfaceArea( RnGeometryMath::Merge( bounds, GetBounds() ) );
	float inherited = 0;
	int current = root;

	while ( !pool.nodes[current].IsLeaf() )
	{
		const Node& n = pool.nodes[current];
		float merged = RnGeometryMath::SurfaceArea( RnGeometryMath::Merge( bounds, n.Bounds() ) );

		if ( inherited + merged < bestCost )
		{
			bestCost = inherited + merged;
			best = current;
		}

		inherited += merged - RnGeometryMath::SurfaceArea( n.Bounds() );

		auto lowerBound = [&]( int index )
		{
			const Node& child = pool.nodes[index];
			float cost = inherited + RnGeometryMath::SurfaceArea( RnGeometryMath::Merge( bounds, child.Bounds() ) );

			if ( !child.IsLeaf() )
				return cost + std::min( leafArea - RnGeometryMath::SurfaceArea( child.Bounds() ), 0.f );

			if ( cost < bestCost )
			{
				best = index;
				bestCost = cost;
			}

			return FLT_MAX;
		};
		float left = lowerBound( n.child1 );
		float right = lowerBound( n.child2 );

		if ( left >= bestCost && right >= bestCost )
			break;

		if ( left == right )
		{
			RnVector3 a = RnGeometryMath::BoundsCenter( pool.nodes[n.child1].Bounds() ) - RnGeometryMath::BoundsCenter( bounds );
			RnVector3 b = RnGeometryMath::BoundsCenter( pool.nodes[n.child2].Bounds() ) - RnGeometryMath::BoundsCenter( bounds );
			left = a.LengthSquared();
			right = b.LengthSquared();
		}

		current = left < right ? n.child1 : n.child2;
	}

	return best;
}

void RnDynamicTree::Rotate( int index )
{
	Node* nodes = pool.nodes;
	Node& n = nodes[index];

	if ( n.height <= 1 )
		return;

	// Try swapping either child with either of its sibling's children.
	// Only the two child areas change. A leaf sibling permits equal cost.
	const Node& a = nodes[n.child1];
	const Node& b = nodes[n.child2];
	bool both = !a.IsLeaf() && !b.IsLeaf();
	float best = both
		? RnGeometryMath::SurfaceArea( a.Bounds() ) + RnGeometryMath::SurfaceArea( b.Bounds() )
		: RnGeometryMath::SurfaceArea( a.IsLeaf() ? b.Bounds() : a.Bounds() );

	int *outer = nullptr, *inner = nullptr;
	auto consider = [&]( int& sibling, int& promote, int keep )
	{
		float cost = RnGeometryMath::SurfaceArea( RnGeometryMath::Merge( nodes[sibling].Bounds(), nodes[keep].Bounds() ) );

		if ( both )
			cost += RnGeometryMath::SurfaceArea( nodes[sibling].Bounds() );

		if ( cost < best || ( !both && cost == best ) )
		{
			best = cost;
			outer = &sibling;
			inner = &promote;
		}
	};

	if ( !b.IsLeaf() )
	{
		Node& branch = nodes[n.child2];
		consider( n.child1, branch.child1, branch.child2 );
		consider( n.child1, branch.child2, branch.child1 );
	}

	if ( !a.IsLeaf() )
	{
		Node& branch = nodes[n.child1];
		consider( n.child2, branch.child1, branch.child2 );
		consider( n.child2, branch.child2, branch.child1 );
	}

	if ( outer )
	{
		int branch = nodes[*inner].parent;
		std::swap( *outer, *inner );
		nodes[*outer].parent = index;
		nodes[*inner].parent = branch;
		Refit( nodes[branch], nodes );
		Refit( n, nodes );
	}
}

void RnDynamicTree::AdjustAncestors( int index, bool rotate )
{
	while ( index != -1 )
	{
		Refit( pool.nodes[index], pool.nodes );

		if ( rotate )
			Rotate( index );

		index = pool.nodes[index].parent;
	}
}

void RnDynamicTree::RemoveLeaf( int leaf )
{
	if ( root == leaf )
	{
		root = -1;
		return;
	}

	int parent = pool.nodes[leaf].parent;
	const Node& p = pool.nodes[parent];
	int sibling = p.child1 == leaf ? p.child2 : p.child1;
	pool.nodes[sibling].parent = p.parent;

	if ( p.parent == -1 )
	{
		root = sibling;
	}
	else
	{
		Node& grand = pool.nodes[p.parent];
		( grand.child1 == parent ? grand.child1 : grand.child2 ) = sibling;
		AdjustAncestors( p.parent, false );
	}

	pool.Free( parent );
}

void* RnDynamicTree::DestroyProxy( int leaf )
{
	void* data = pool.nodes[leaf].userData;
	RemoveLeaf( leaf );
	pool.Free( leaf );
	--proxyCount;
	return data;
}

void RnDynamicTree::Validate( int ) const
{
	// The pinned build has a single ret.
}

void RnDynamicTree::InsertLeaf( int leaf, bool rotate )
{
	if ( root == -1 )
	{
		root = leaf;
		pool.nodes[leaf].parent = -1;
		return;
	}

	int sibling = FindBestSibling( pool.nodes[leaf].Bounds() );
	int parent = pool.Alloc(); // May relocate every node.
	Node* nodes = pool.nodes;
	int grand = nodes[sibling].parent;
	nodes[parent] = { {}, sibling, {}, leaf, grand, 0, nullptr };

	if ( grand == -1 )
	{
		root = parent;
	}
	else
	{
		Node& g = nodes[grand];
		( g.child1 == sibling ? g.child1 : g.child2 ) = parent;
	}

	nodes[sibling].parent = nodes[leaf].parent = parent;
	AdjustAncestors( parent, rotate );
}

bool RnDynamicTree::MoveProxy( int leaf, const Box& bounds )
{
	RemoveLeaf( leaf );

	Node& n = pool.nodes[leaf];
	n = { {bounds.mins}, -1, bounds.maxs, -1, -1, 0, n.userData };
	InsertLeaf( leaf, false );
	return true;
}

int RnDynamicTree::CreateProxy( const Box& bounds, void* data )
{
	int leaf = pool.Alloc();
	pool.nodes[leaf] = { {bounds.mins}, -1, bounds.maxs, -1, -1, 0, data };
	InsertLeaf( leaf, true );
	++proxyCount;
	return leaf;
}

static bool Matches( const RnShape& shape, unsigned int category, unsigned int mask )
{
	unsigned int bits[2];
	std::memcpy( bits, shape.filter.data, sizeof bits );
	return ( category & bits[1] ) && ( mask & bits[0] );
}

template<class Report>
static void QueryLeaves( const RnDynamicTree& tree, Box box, Report report )
{
	const RnQuerySIMD::Bounds query{ RnQuerySIMD::Load(box.mins), RnQuerySIMD::Load(box.maxs) };
	Traverse( tree, [&]( int i, const Node& n )
	{
		if ( !query.Overlaps( RnQuerySIMD::NodeBounds(n) ) )
			return Step::Skip;

		if ( n.IsLeaf() )
			report( i, n.userData );

		return Step::Descend;
	} );
}

template<class Report>
static float Sweep( const RnDynamicTree& tree, RnVector3 start, RnVector3 delta, RnVector3 extent, float fraction, Report report )
{
	RnQuerySIMD::SweepBox sweep( start, delta, extent, fraction );
	Traverse( tree, [&]( int, const Node& n )
	{
		if ( !sweep.Intersects( RnQuerySIMD::NodeBounds(n) ) )
			return Step::Skip;

		if ( n.IsLeaf() )
		{
			float hit = report( static_cast<RnShape*>( n.userData ), fraction );

			if ( hit == 0 )
			{
				fraction = 0;
				return Step::Stop;
			}

			if ( hit < fraction )
			{
				fraction = hit;
				sweep.Clip( fraction );
			}
		}

		return Step::Descend;
	} );
	return fraction;
}

static float Record( RnRayCastCallback& result, RnShape* shape, const RnShape::CastResult& hit, float fraction )
{
	if ( hit.fraction >= fraction )
		return 1;

	const RnTransform& frame = shape->body->transform;
	result = { shape->body, shape, hit.fraction, frame.TransformPoint( hit.point ),
	           frame.orientation.Rotate( hit.normal ), hit.index };
	return hit.fraction;
}

static float RayHit( RnRayCastCallback& result, RnShape* shape, RnVector3 start, RnVector3 end, float fraction )
{
	const RnTransform& frame = shape->body->transform;
	RnQuaternion inv = frame.orientation.Conjugate();
	RnShape::CastResult hit = shape->CastRay( inv.Rotate( start - frame.position ),
	                                 inv.Rotate( end - frame.position ), fraction );
	return Record( result, shape, hit, fraction );
}

static RnShape::CastResult ShapeHit( RnShape* shape, const RnTransform& start, RnVector3 end, const RnGeometry& geometry,
                              const Box& box, float fraction )
{
	const RnTransform& frame = shape->body->transform;
	RnQuaternion a = frame.orientation, b = start.orientation;
	RnVector3 u{ a.x,a.y,a.z }, v{ b.x,b.y,b.z };
	RnVector3 xyz = v.Cross( u ) + v * a.w - u * b.w;
	RnQuaternion q = a.Conjugate();
	RnTransform inv{ q.Rotate( -frame.position ), q };
	RnTransform local{ q.Rotate( start.position - frame.position ), { xyz.x, xyz.y, xyz.z, u.Dot( v ) + a.w*b.w } };
	return shape->CastShape( local, q.Rotate( end - frame.position ), geometry, RnGeometryMath::TransformBounds( box, inv, 0 ), fraction );
}

void RnDynamicTree::Query( RnArray<int>& indices, const Box& bounds ) const
{
	QueryLeaves( *this, bounds, [&]( int i, void* )
	{
		indices.PushBack( i );
	} );
}

void RnDynamicTree::Query( const Box& bounds, RnQueryCallback& callback ) const
{
	QueryLeaves( *this, bounds, [&]( int, void* data )
	{
		callback.results->PushBack( static_cast<RnShape*>( data ) );
	} );
}

void RnDynamicTree::Query( const Box& bounds, RnFilteredQueryCallback& callback ) const
{
	QueryLeaves( *this, bounds, [&]( int, void* data )
	{
		RnShape* shape = static_cast<RnShape*>( data );

		if ( Matches( *shape, callback.category, callback.mask ) )
			callback.results->PushBack( shape );
	} );
}

float RnFilteredRayCastCallback::operator()( void* data, const RnVector3& start, const RnVector3& end, float limit )
{
	RnShape* target = static_cast<RnShape*>( data );

	if ( !Matches( *target, category, mask ) )
		return 1;

	return RayHit( *this, target, start, end, limit );
}

float RnFilteredShapeCastCallback::operator()( void* data, const RnTransform& start, const RnVector3& end,
                                               const RnGeometry& geometry, const Box& box, float limit )
{
	RnShape* target = static_cast<RnShape*>( data );

	if ( !Matches( *target, category, mask ) )
		return 1;

	return Record( *this, target, ShapeHit( target, start, end, geometry, box, limit ), limit );
}

float RnDynamicTree::CastRay( const RnVector3& start, const RnVector3& end, float fraction, RnRayCastCallback& callback ) const
{
	return Sweep( *this, start, end - start, {}, fraction, [&]( RnShape* shape, float limit )
	{
		return RayHit( callback, shape, start, end, limit );
	} );
}

float RnDynamicTree::CastRay( const RnVector3& start, const RnVector3& end, float fraction, RnFilteredRayCastCallback& callback ) const
{
	return Sweep( *this, start, end - start, {}, fraction, [&]( RnShape* shape, float limit )
	{
		return callback( shape, start, end, limit );
	} );
}

float RnDynamicTree::CastShape( const RnTransform& start, const RnVector3& end, const RnGeometry& geometry,
                                const Box& box, float fraction, RnShapeCastCallback& callback ) const
{
	RnVector3 center = RnGeometryMath::BoundsCenter( box );
	return Sweep( *this, center, end - start.position, box.maxs - center, fraction,
	              [&]( RnShape* shape, float limit )
	{
		return Record( callback, shape, ShapeHit( shape, start, end, geometry, box, limit ), limit );
	} );
}

float RnDynamicTree::CastShape( const RnTransform& start, const RnVector3& end, const RnGeometry& geometry,
                                const Box& box, float fraction, RnFilteredShapeCastCallback& callback ) const
{
	RnVector3 center = RnGeometryMath::BoundsCenter( box );
	return Sweep( *this, center, end - start.position, box.maxs - center, fraction,
	              [&]( RnShape* shape, float limit )
	{
		return callback( shape, start, end, geometry, box, limit );
	} );
}

float RnDynamicTree::CastShape( const RnTransform& start, const RnVector3& end, const RnGeometry& geometry,
                                const Box& box, float fraction, VRnFluidShapeCollector& callback ) const
{
	RnVector3 center = RnGeometryMath::BoundsCenter( box );
	std::vector<RnShape*>& results = *callback.results;
	return Sweep( *this, center, end - start.position, box.maxs - center, fraction,
	              [&]( RnShape* shape, float limit )
	{
		RnShape::CastResult hit = ShapeHit( shape, start, end, geometry, box, limit );

		if ( hit.fraction < limit && std::find( results.begin(), results.end(), shape ) == results.end() )
			results.push_back( shape );

		return 1.f; // Collect all distinct shapes without clipping at the first hit.
	} );
}

float RnDynamicTree::CastShape( const RnTransform& start, const RnVector3& end, const RnGeometry& geometry,
                                const Box& box, float fraction, RnWheelCastCallback& callback ) const
{
	RnVector3 center = RnGeometryMath::BoundsCenter( box );
	return Sweep( *this, center, end - start.position, box.maxs - center, fraction,
	              [&]( RnShape* shape, float limit )
	{
		if ( shape->body == callback.vehicle->chassis )
			return 1.0f;

		for ( const RnVehicleBodies::Wheel& wheel : callback.vehicle->wheels )
			if ( shape->body == wheel.body )
				return 1.0f;

		return callback( shape, start, end, geometry, box, limit );
	} );
}
