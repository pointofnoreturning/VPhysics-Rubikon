//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#include "rubikon/rnmath.inl"
#include "rubikon/broadphase.h"
#include "rubikon/body.h"
#include "rubikon/contact.h"
#include "rubikon/joint.h"
#include "rubikon/shape.h"
#include "rubikon/world.h"
#include <taskflow/algorithm/for_each.hpp>
#include <algorithm>
#include <cstring>
#include <memory>

static RnProxy MakeProxy( int tree, int leaf )
{
	return { ( static_cast<unsigned int>( leaf ) << 2 ) | static_cast<unsigned int>( tree ) };
}

static bool ShouldCollide( const RnWorld& world, RnShape* first, RnShape* second )
{
	RnBody* a = first->body;
	RnBody* b = second->body;

	if ( a == b || ( a->type != RnBodyType::Dynamic && b->type != RnBodyType::Dynamic ) )
		return false;

	// The two searches independently choose the shorter adjacency list.
	bool fewerJoints = a->jointCount <= b->jointCount;

	for ( RnJointEdge* edge = ( fewerJoints ? a : b )->joints; edge; edge = edge->next )
		if ( edge->other == ( fewerJoints ? b : a ) && edge->joint->enabled && !edge->joint->collideConnected )
			return false;

	if ( first->type == RnShapeType::Mesh && second->type == RnShapeType::Mesh )
		return false;

	if ( !first->filter.Allows( second->filter ) )
		return false;

	if ( world.callbacks && !world.callbacks->ShouldCollide( a, b ) )
		return false;

	bool fewerContacts = a->contactCount <= b->contactCount;

	for ( RnContactEdge* edge = ( fewerContacts ? a : b )->contacts; edge; edge = edge->next )
	{
		if ( edge->other != ( fewerContacts ? b : a ) )
			continue;

		RnShape* const (&shapes)[2] = edge->contact->shapes;

		if ( ( shapes[0] == first && shapes[1] == second ) || ( shapes[0] == second && shapes[1] == first ) )
			return false;
	}

	return true;
}

RnBroadphase::RnBroadphase( tf::Executor* tasks, RnWorld* owner )
	: executor( tasks )
	, world( owner )
{
}

RnProxy RnBroadphase::CreateProxy( const RnBounds3& bounds, RnShape* shape )
{
	if ( !shape )
		return {};

	int tree = static_cast<int>( shape->body->type );
	RnProxy proxy = MakeProxy( tree, trees[tree].CreateProxy( bounds, shape ) );
	BufferMove( proxy );
	return proxy;
}

void RnBroadphase::MoveProxy( RnProxy proxy, const RnBounds3& bounds )
{
	if ( proxy.Valid() && trees[proxy.Tree()].MoveProxy( proxy.Leaf(), bounds ) )
		BufferMove( proxy );
}

void RnBroadphase::TouchProxy( RnProxy proxy )
{
	if ( proxy.Valid() )
		BufferMove( proxy );
}

int RnBroadphase::GetProxyCount() const
{
	return trees[0].proxyCount + trees[1].proxyCount + trees[2].proxyCount;
}

void RnBroadphase::BufferMove( RnProxy proxy )
{
	moves.PushBack( proxy );
}

void RnBroadphase::UnbufferMove( RnProxy proxy )
{
	for ( RnProxy* p = moves.first; p != moves.last; ++p )
		if ( *p == proxy )
			*p = {};
}

RnShape* RnBroadphase::DestroyProxy( RnProxy proxy )
{
	if ( !proxy.Valid() )
		return nullptr;

	UnbufferMove( proxy );
	return static_cast<RnShape*>( trees[proxy.Tree()].DestroyProxy( proxy.Leaf() ) );
}

RnShape* RnBroadphase::GetShape( RnProxy proxy ) const
{
	return proxy.Valid()
		? static_cast<RnShape*>( trees[proxy.Tree()].pool.nodes[proxy.Leaf()].userData )
		: nullptr;
}

void RnBroadphase::Update( RnArray<RnProxyPair>& pairs )
{
	size_t workers = executor ? executor->num_workers() : 1;
	RnArray<RnArray<int>> indices( workers );
	RnArray<RnArray<RnProxyPair>> candidates( workers );
	tf::Taskflow flow;
	auto collect = [&]( int i )
	{
		RnProxy proxy = moves[i];
		if ( !proxy.Valid() )
			return;

		int worker = executor ? executor->this_worker_id() : 0;
		RnArray<int>& hits = indices[worker];
		RnArray<RnProxyPair>& output = candidates[worker];
		RnBounds3 bounds = trees[proxy.Tree()].pool.nodes[proxy.Leaf()].Bounds();
		RnShape* shape = GetShape( proxy );

		for ( int tree = 0; tree < 3; ++tree )
		{
			hits.clear();
			trees[tree].Query( hits, bounds );

			for ( int* id = hits.first; id != hits.last; ++id )
			{
				RnProxy other = MakeProxy( tree, *id );

				if ( proxy == other || !ShouldCollide( *world, shape, GetShape( other ) ) )
					continue;

				output.PushBack( other < proxy
					? RnProxyPair{ other, proxy }
					: RnProxyPair{ proxy, other } );
			}
		}
	};

	if ( executor )
	{
		flow.for_each_index( 0, moves.Count(), 1, collect );
		executor->run( flow ).get();
	}
	else
	{
		for ( int i = 0; i < moves.Count(); ++i )
			collect( i );
	}

	// Merge only after every worker has finished. Pair order is independent
	// of the guided partitioner and duplicate moves are deliberately allowed.
	int count = 0;

	for ( size_t i = 0; i < workers; ++i )
		count += candidates[i].Count();

	pairs.clear();
	pairs.Reserve( count );

	for ( size_t i = 0; i < workers; ++i )
	{
		const RnArray<RnProxyPair>& batch = candidates[i];

		if ( batch.Count() )
			pairs.last = std::copy( batch.first, batch.last, pairs.last );
	}

	if ( count > 1 )
	{
		std::sort( pairs.first, pairs.last );
		pairs.last = std::unique( pairs.first, pairs.last );
	}

	moves.clear();
}

void RnBody::MoveProxies()
{
	RnTransform from{
		sweepCenter - sweepOrientation.Rotate( localMassCenter ),
		sweepOrientation
	};
	RnTransform to = transform;

	if ( isVehicleWheel )
		AdjustWheelSpeculativeTransform( to );

	for ( RnListNode<RnShape>* node = shapes.next; node != &shapes; node = node->next )
		static_cast<RnShape*>( node )->Update( world->broadphase, from, to );
}

void RnShape::Update( RnBroadphase* phase, const RnTransform& from, const RnTransform& to )
{
	RnBounds3 a = ComputeBounds( from ), b = ComputeBounds( to );
	RnVector3 lo = a.mins.Min( b.mins ), hi = a.maxs.Max( b.maxs );
	RnVector3 margin{ 16, 16, 16 };
	bool contained = !bounds.mins.Exceeds( lo ) && !hi.Exceeds( bounds.maxs );
	bool oversized = !bounds.mins.Exceeds( lo - margin ) && !(hi + margin).Exceeds( bounds.maxs );

	if ( contained && !oversized )
		return;

	RnVector3 padding = body->type == RnBodyType::Static ? RnVector3{} : RnVector3{ 4, 4, 4 };
	bounds = { lo - padding, hi + padding };

	if ( phase && proxy.Valid() )
		phase->MoveProxy( proxy, bounds );
}
