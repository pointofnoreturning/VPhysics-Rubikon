//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#include "rubikon/event.h"
#include "rubikon/world.h"
#include "rubikon/body.h"
#include "rubikon/contact.h"
#include "rubikon/shape.h"
#include "rubikon/broadphase.h"
#include "rubikon/rnmath.inl"
#include "rubikon/sphericaljoint.h"
#include "rubikon/distancejoint.h"
#include "rubikon/revolutejoint.h"
#include "rubikon/prismaticjoint.h"
#include "rubikon/rigidjoint.h"
#include "rubikon/pulley.h"
#include "rubikon/wheeljoint.h"
#include "rubikon/vehicle.h"
#include "timer.h"
#include "rubikon/convexcontact.h"
#include "meshcontact.h"
#include "rubikon/wheelcontact.h"
#include "island.h"
#include <taskflow/algorithm/for_each.hpp>
#include <memory>
#include "rubikon/array.h"
#include "rubikon/convexcontact.h"
#include "meshcontact.h"
#include "rubikon/wheelcontact.h"
#include "island.h"
#include <taskflow/taskflow.hpp>
#include <cstring>

template<class T>
static void Append( RnListNode<T>& head, T* node, int& count )
{
	node->prev = head.prev;
	node->next = &head;
	head.prev->next = node;
	head.prev = node;
	++count;
}

template<class T>
static void Unlink( T* node, int& count )
{
	node->prev->next = node->next;
	node->next->prev = node->prev;
	node->prev = node->next = node;
	--count;
}

static void TouchSmallerBody( RnBroadphase& phase, RnBody* a, RnBody* b )
{
	RnBody* body = a->shapeCount <= b->shapeCount ? a : b;

	for ( RnListNode<RnShape>* n = body->shapes.next; n != &body->shapes; n = n->next )
		phase.TouchProxy( static_cast<RnShape*>( n )->proxy );
}

template<class T>
static T* RegisterJoint( RnWorld& world, T* joint )
{
	RnJoint* base = joint;

	if ( !base->collideConnected )
		world.RemoveContacts( base->bodies[0], base->bodies[1] );

	Append( world.joints, base, world.jointCount );
	RnEvent::JointAdded.Emit( &world, joint );
	return joint;
}

static RnQuaternion WheelBasis( RnVector3 left, RnVector3 up )
{
	RnVector3 y = left.Unit();
	RnVector3 x = y.Cross( up ).Unit();
	RnVector3 z = x.Cross( y );
	return rnQuaternionFromBasis( x, y, z );
}

static RnTransform LocalFrame( RnBody* body, RnVector3 anchor, RnQuaternion rotation )
{
	return { body->transform.InverseTransformPoint( anchor ), body->transform.orientation.Conjugate() * rotation };
}

static RnTransform LocalAnchor( RnBody* body, const RnVector3& anchor )
{
	return { body->transform.InverseTransformPoint( anchor ), { 0, 0, 0, 1 } };
}

RnWorld::~RnWorld()
{
	while ( contacts.prev != &contacts )
	{
		RnContact* contact = static_cast<RnContact*>( contacts.prev );
		Unlink( contact, contactCount );
		DeactivateContact( contact );

		if ( contact->IsTouching() )
			RnEvent::TouchEnd.Emit( this, contact );

		delete contact;
	}
	while ( joints.prev != &joints )
	{
		RnJoint* joint = static_cast<RnJoint*>( joints.prev );
		Unlink( joint, jointCount );
		RnEvent::JointRemoved.Emit( this, joint );
		delete joint;
	}
	while ( bodies.prev != &bodies )
		RemoveBody( static_cast<RnBody*>( bodies.prev ) );

	delete broadphase;
}

void RnWorld::EnableAutoSleeping( bool enabled )
{
	if ( autoSleeping && !enabled )
		for ( RnListNode<RnBody>* n = bodies.next; n != &bodies; n = n->next )
			static_cast<RnBody*>( n )->WakeUp();

	autoSleeping = enabled;
}

RnBody* RnWorld::AddBody()
{
	RnBody* body = new RnBody( this );
	Append( bodies, body, bodyCount );
	RnEvent::BodyAdded.Emit( this, body );
	return body;
}

void RnWorld::RemoveJoint( RnJoint* joint )
{
	if ( !joint || joint->world != this )
		return;

	RnBody* a = joint->bodies[0];
	RnBody* b = joint->bodies[1];
	a->WakeUp();
	b->WakeUp();

	if ( !joint->collideConnected )
		TouchSmallerBody( *broadphase, a, b );

	Unlink( joint, jointCount );
	RnEvent::JointRemoved.Emit( this, joint );

	if ( joint->type == RnJointType::Vehicle )
		vehicles.last = std::remove( vehicles.first, vehicles.last, joint );

	delete joint;
}

void RnWorld::DisableJoint( RnJoint* joint )
{
	if ( !joint || joint->world != this || !joint->enabled )
		return;

	RnBody* a = joint->bodies[0];
	RnBody* b = joint->bodies[1];
	a->WakeUp();
	b->WakeUp();
	joint->enabled = false;
	joint->ResetLambdas();

	if ( !joint->collideConnected )
		TouchSmallerBody( *broadphase, a, b );
}

const RnArray<RnContact*>& RnWorld::GetActiveContactList() const
{
	return activeContacts;
}

const RnWorldSample& RnWorld::GetSample() const
{
	return sample;
}

void RnWorld::DeactivateBody( RnBody* body )
{
	if ( body->activeIndex < 0 )
		return;

	activeBodies[body->activeIndex] = nullptr;
	body->activeIndex = -1;
}

void RnWorld::ActivateContact( RnContact* contact )
{
	if ( contact->activeIndex < 0 )
		contact->activeIndex = activeContacts.PushBack( contact );
}

void RnWorld::DeactivateContact( RnContact* contact )
{
	if ( contact->activeIndex < 0 )
		return;

	activeContacts[contact->activeIndex] = nullptr;
	contact->activeIndex = -1;
}

void RnWorld::RemoveContact( RnContact* contact, bool wake )
{
	if ( contact->IsTouching() && wake && !contact->shapes[0]->IsSensor() && !contact->shapes[1]->IsSensor() )
	{
		contact->bodies[0]->WakeUp();
		contact->bodies[1]->WakeUp();
	}

	DeactivateContact( contact );

	if ( contact->IsTouching() )
	{
		if ( callbacks )
			callbacks->OnEndTouch( contact );

		RnEvent::TouchEnd.Emit( this, contact );
	}

	Unlink( contact, contactCount );
	delete contact;
}

void RnWorld::RemoveBody( RnBody* body )
{
	if ( !body || body->world != this )
		return;

	while ( body->contacts )
		RemoveContact( body->contacts->contact, true );

	for ( RnJointEdge* edge = body->joints; edge; )
	{
		RnJoint* joint = edge->joint;
		edge = edge->next;
		RemoveJoint( joint );
	}

	DeactivateBody( body );
	Unlink( body, bodyCount );
	RnEvent::BodyRemoved.Emit( this, body );
	delete body;
}

RnSphericalJoint* RnWorld::AddSphericalJoint( RnBody* a, const RnTransform& frameA, RnBody* b, const RnTransform& frameB, bool collide )
{
	if ( !a || !b || a == b || a->world != this || b->world != this )
		return nullptr;

	return RegisterJoint( *this, new RnSphericalJoint( this, a, frameA, b, frameB, collide ) );
}

RnSphericalJoint* RnWorld::AddSphericalJoint( RnBody* a, RnBody* b, const RnVector3& anchor, bool collide )
{
	if ( !a || !b )
		return nullptr;

	RnTransform frameA = LocalAnchor( a, anchor );
	RnTransform frameB = LocalAnchor( b, anchor );
	return AddSphericalJoint( a, frameA, b, frameB, collide );
}

RnDistanceJoint* RnWorld::AddDistanceJoint( RnBody* a, const RnTransform& frameA, RnBody* b, const RnTransform& frameB, bool collide )
{
	if ( !a || !b || a == b || a->world != this || b->world != this )
		return nullptr;

	return RegisterJoint( *this, new RnDistanceJoint( this, a, frameA, b, frameB, collide ) );
}

RnDistanceJoint* RnWorld::AddDistanceJoint( RnBody* a, RnBody* b, const RnVector3& anchor, bool collide )
{
	if ( !a || !b )
		return nullptr;

	RnTransform frameA = LocalAnchor( a, anchor );
	RnTransform frameB = LocalAnchor( b, anchor );
	return AddDistanceJoint( a, frameA, b, frameB, collide );
}

RnRevoluteJoint* RnWorld::AddRevoluteJoint( RnBody* a, const RnTransform& frameA, RnBody* b, const RnTransform& frameB, bool collide, bool block )
{
	if ( !a || !b || a == b || a->world != this || b->world != this )
		return nullptr;

	if ( block )
		return RegisterJoint( *this, new RnRevoluteBlockJoint( this, a, frameA, b, frameB, collide ) );

	return RegisterJoint( *this, new RnRevoluteJoint( this, a, frameA, b, frameB, collide ) );
}

RnRevoluteJoint* RnWorld::AddRevoluteJoint( RnBody* a, RnBody* b, const RnVector3& anchor, const RnVector3& axis, bool collide, bool block )
{
	if ( !a || !b )
		return nullptr;

	RnQuaternion rotation = RnGeometryMath::AlignZ( axis );
	return AddRevoluteJoint( a, LocalFrame( a, anchor, rotation ), b, LocalFrame( b, anchor, rotation ), collide, block );
}

RnPrismaticJoint* RnWorld::AddPrismaticJoint( RnBody* a, const RnTransform& frameA, RnBody* b, const RnTransform& frameB, bool collide, bool block )
{
	if ( !a || !b || a == b || a->world != this || b->world != this )
		return nullptr;

	if ( block )
		return RegisterJoint( *this, new RnPrismaticBlockJoint( this, a, frameA, b, frameB, collide ) );

	return RegisterJoint( *this, new RnPrismaticJoint( this, a, frameA, b, frameB, collide ) );
}

RnPrismaticJoint* RnWorld::AddPrismaticJoint( RnBody* a, RnBody* b, const RnVector3& anchor, const RnVector3& axis, bool collide, bool block )
{
	if ( !a || !b )
		return nullptr;

	RnQuaternion rotation = RnGeometryMath::AlignZ( axis );
	return AddPrismaticJoint( a, LocalFrame( a, anchor, rotation ), b, LocalFrame( b, anchor, rotation ), collide, block );
}

RnRigidJoint* RnWorld::AddRigidJoint( RnBody* a, const RnTransform& frameA, RnBody* b, const RnTransform& frameB, bool collide, bool block )
{
	if ( !a || !b || a == b || a->world != this || b->world != this )
		return nullptr;

	if ( block )
		return RegisterJoint( *this, new RnRigidBlockJoint( this, a, frameA, b, frameB, collide ) );

	return RegisterJoint( *this, new RnRigidJoint( this, a, frameA, b, frameB, collide ) );
}

RnRigidJoint* RnWorld::AddRigidJoint( RnBody* a, RnBody* b, const RnVector3& anchor, bool collide, bool block )
{
	if ( !a || !b )
		return nullptr;

	RnTransform frameA = LocalAnchor( a, anchor );
	RnTransform frameB = LocalAnchor( b, anchor );
	frameB.orientation = b->transform.orientation.Conjugate() * a->transform.orientation;

	return AddRigidJoint( a, frameA, b, frameB, collide, block );
}

void RnWorld::EnableJoint( RnJoint* joint )
{
	if ( !joint || joint->world != this || joint->enabled )
		return;

	RnBody* a = joint->bodies[0];
	RnBody* b = joint->bodies[1];
	a->WakeUp();
	b->WakeUp();
	joint->enabled = true;
	joint->ResetLambdas();

	if ( !joint->collideConnected )
		RemoveContacts( a, b );
}

RnPulleyJoint* RnWorld::AddPulleyJoint( RnBody* a, const RnTransform& frameA, const RnVector3& groundA, RnBody* b, const RnTransform& frameB, const RnVector3& groundB, float ratio, bool rigid, bool collide )
{
	if ( !a || !b || a == b || a->world != this || b->world != this || !( ratio > 0 ) )
		return nullptr;

	return RegisterJoint( *this, new RnPulleyJoint( this, a, frameA, groundA, b, frameB, groundB, ratio, rigid, collide ) );
}

RnPulleyJoint* RnWorld::AddPulleyJoint( RnBody* a, const RnVector3& anchorA, const RnVector3& groundA, RnBody* b, const RnVector3& anchorB, const RnVector3& groundB, float ratio, bool rigid, bool collide )
{
	if ( !a || !b )
		return nullptr;

	return AddPulleyJoint( a, LocalAnchor( a, anchorA ), groundA, b, LocalAnchor( b, anchorB ), groundB, ratio, rigid, collide );
}

void RnWorld::RemoveContacts( RnBody* a, RnBody* b )
{
	if ( a->contactCount > b->contactCount )
		std::swap( a, b );

	for ( RnContactEdge* edge = a->contacts; edge; )
	{
		RnContactEdge* current = edge;
		edge = edge->next;

		if ( current->other == b )
			RemoveContact( current->contact, true );
	}
}

bool RnWorld::VerifyActiveContacts()
{
	int count = 0;

	for ( RnContact** slot = activeContacts.first; slot != activeContacts.last; ++slot )
		count += *slot != nullptr;

	if ( count > contactCount )
		return false;

	for ( RnBody** slot = activeBodies.first; slot != activeBodies.last; ++slot )
	{
		if ( !*slot )
			continue;

		for ( RnContactEdge* edge = (*slot)->contacts; edge; edge = edge->next )
			if ( std::find( activeContacts.first, activeContacts.last, edge->contact ) == activeContacts.last )
				return false;
	}

	return true;
}

bool RnWorld::VerifyActiveBodies()
{
	int count = 0;

	for ( RnBody** slot = activeBodies.first; slot != activeBodies.last; ++slot )
		count += *slot != nullptr;

	if ( count > bodyCount )
		return false;

	for ( RnListNode<RnBody>* node = bodies.next; node != &bodies; node = node->next )
	{
		RnBody* body = static_cast<RnBody*>( node );

		if ( body->type == RnBodyType::Static || body->asleep )
		{
			if ( body->activeIndex >= 0 )
				return false;
		}
		else if ( std::find( activeBodies.first, activeBodies.last, body ) == activeBodies.last )
		{
			return false;
		}
	}

	return true;
}

RnWorld::RnWorld( tf::Executor* worker )
	: executor( worker )
	, broadphase( new RnBroadphase( worker, this ) )
{
}

void RnWorld::ActivateBody( RnBody* body )
{
	if ( body->activeIndex < 0 && body->type != RnBodyType::Static )
		body->activeIndex = activeBodies.PushBack( body );
}

template<class F>
static void RunTasks( tf::Executor* executor, int count, F task )
{
	if ( !executor )
	{
		for ( int i = 0; i < count; ++i )
			task( i );

		return;
	}

	tf::Taskflow flow;
	flow.for_each_index( 0, count, 1, task );
	executor->run( flow ).get();
}

static void CollideContact( RnContact* contact, IRnSource1Callbacks* callbacks )
{
	if ( !contact )
		return;

	contact->activeIndex = -1;
	const RnBounds3& a = contact->shapes[0]->bounds;
	const RnBounds3& b = contact->shapes[1]->bounds;
	bool before = contact->IsTouching();

	if ( a.mins.Exceeds( b.maxs ) || b.mins.Exceeds( a.maxs ) )
	{
		contact->touchFlags |= 1;

		if ( before && callbacks )
			callbacks->OnEndTouch( contact );

		return;
	}

	contact->Collide();

	bool after = contact->IsTouching();

	if ( callbacks && before != after )
	{
		if ( after )
			callbacks->OnStartTouch( contact );
		else
			callbacks->OnEndTouch( contact );
	}

	contact->touchFlags |= ( before ? 2 : 0 ) | ( after ? 4 : 0 );
}

static void rnCollectSleepingBodiesOnTouchEnd( RnContact* contact, RnArray<RnBody*>& wake )
{
	for ( int i = 0; i < 2; ++i )
	{
		RnBody* body = contact->bodies[i];
		RnBody* other = contact->bodies[1-i];

		if ( body->type == RnBodyType::Dynamic && body->asleep &&
		     ( other->type == RnBodyType::Static || !other->asleep ) )
			wake.PushBack( body );
	}
}

static void RecordTime( RnWorldSample::Timing& timing, unsigned long long start )
{
	timing.current = rnTicksToMilliSeconds( rnGetTicks() - start );
	timing.peak = std::max( timing.current, timing.peak );
}

RnRayCastCallback RnWorld::CastRay( const RnVector3& start, const RnVector3& end ) const
{
	RnRayCastCallback callback;
	float fraction = 1;

	for ( int i = 0; i < 3; ++i )
	{
		fraction = broadphase->trees[i].CastRay( start, end, fraction, callback );

		if ( fraction == 0 )
			break;
	}

	if ( callback.fraction < 1 )
		return callback;

	return {};
}

RnRayCastCallback RnWorld::CastRay( const RnVector3& start, const RnVector3& end, RnFilter filter, unsigned int trees ) const
{
	RnFilteredRayCastCallback callback;
	std::memcpy( &callback.category, filter.data, 4 );
	std::memcpy( &callback.mask, filter.data + 4, 4 );

	float fraction = 1;

	for ( int i = 0; i < 3; ++i )
	{
		if ( !( trees & ( 1u << i ) ) )
			continue;

		fraction = broadphase->trees[i].CastRay( start, end, fraction, callback );

		if ( fraction == 0 )
			break;
	}

	if ( callback.fraction < 1 )
		return callback;

	return {};
}

RnShapeCastCallback RnWorld::CastShape( const RnTransform& start, const RnVector3& end, const RnGeometry& geometry ) const
{
	RnShapeCastCallback callback;
	RnBounds3 bounds = geometry.ComputeBounds( start );
	float fraction = 1;

	for ( int i = 0; i < 3; ++i )
	{
		fraction = broadphase->trees[i].CastShape( start, end, geometry, bounds, fraction, callback );

		if ( fraction == 0 )
			break;
	}

	if ( callback.fraction < 1 )
		return callback;

	return {};
}

RnShapeCastCallback RnWorld::CastShape( const RnTransform& start, const RnVector3& end, const RnGeometry& geometry, RnFilter filter, unsigned int trees ) const
{
	RnFilteredShapeCastCallback callback;
	std::memcpy( &callback.category, filter.data, 4 );
	std::memcpy( &callback.mask, filter.data + 4, 4 );

	RnBounds3 bounds = geometry.ComputeBounds( start );
	float fraction = 1;

	for ( int i = 0; i < 3; ++i )
	{
		if ( !( trees & ( 1u << i ) ) )
			continue;

		fraction = broadphase->trees[i].CastShape( start, end, geometry, bounds, fraction, callback );

		if ( fraction == 0 )
			break;
	}

	if ( callback.fraction < 1 )
		return callback;

	return {};
}

void RnWorld::Query( RnArray<RnShape*>& results, const RnBounds3& bounds ) const
{
	RnQueryCallback callback{ &results };

	for ( int i = 0; i < 3; ++i )
	{
		broadphase->trees[i].Query( bounds, callback );
	}
}

void RnWorld::Query( RnArray<RnShape*>& results, const RnBounds3& bounds, RnFilter filter, unsigned int trees ) const
{
	RnFilteredQueryCallback callback{ &results };
	std::memcpy( &callback.category, filter.data, 4 );
	std::memcpy( &callback.mask, filter.data + 4, 4 );

	for ( int i = 0; i < 3; ++i )
	{
		if ( !( trees & ( 1u << i ) ) )
			continue;

		broadphase->trees[i].Query( bounds, callback );
	}
}

void RnWorld::BuildNewContacts()
{
	RnArray<RnProxyPair> pairs;
	broadphase->Update( pairs );

	for ( RnProxyPair* pair = pairs.first; pair != pairs.last; ++pair )
	{
		RnShape* a = broadphase->GetShape( pair->first );
		RnShape* b = broadphase->GetShape( pair->second );

		if ( a->type > b->type )
			std::swap( a, b );

		RnContact* contact;
		bool wheelA = a->body->isVehicleWheel, wheelB = b->body->isVehicleWheel;

		if ( wheelA != wheelB && rnFindVehicle( wheelA ? a->body : b->body, nullptr ) )
			contact = new RnWheelContact( this, a, b );
		else if ( b->type == RnShapeType::Mesh )
			contact = new RnMeshContact( this, a, b );
		else
			contact = new RnConvexContact( this, a, b );

		ActivateContact( contact );
		Append( contacts, contact, contactCount );
	}
}

// Taskflow worker and runtime wrappers for the loop below.
void RnWorld::Collide()
{
	int count = activeContacts.Count();
	RunTasks( executor, count, [&]( int i ) { CollideContact( activeContacts[i], callbacks ); } );
	RnArray<RnBody*> wake;

	for ( int i = 0; i < count; ++i )
	{
		RnContact* contact = activeContacts[i];
		if ( !contact )
			continue;

		int flags = contact->touchFlags;
		contact->touchFlags = 0;

		if ( flags & 1 )
			Unlink( contact, contactCount );

		if ( ( flags & 1 ) ? contact->IsTouching() : ( flags & 6 ) == 2 )
		{
			RnEvent::TouchEnd.Emit( this, contact );
			rnCollectSleepingBodiesOnTouchEnd( contact, wake );
		}
		else if ( ( flags & 7 ) == 4 )
		{
			RnEvent::TouchBegin.Emit( this, contact );
		}

		if ( flags & 1 )
			delete contact;
	}

	for ( RnVehicle** vehicle = vehicles.first; vehicle != vehicles.last; ++vehicle )
		(*vehicle)->ProcessWheelContacts();

	activeContacts.clear();

	for ( RnBody** entry = wake.first; entry != wake.last; ++entry )
	{
		RnBody* body = *entry;

		if ( body->asleep )
		{
			body->asleep = false;
			body->sleepTime = 0;
			ActivateBody( body );
		}
	}
}

// Taskflow worker and runtime wrappers for the loop below.
void RnWorld::Solve( float dt, int velocityIterations, int positionIterations )
{
	for ( RnWorldSample::Timing& stage : sample.island )
		stage.current = 0;

	unsigned long long start = rnGetTicks();
	unsigned long long previous = islandStamp;
	int capacity = activeBodies.Count();
	RnStackArray<RnIsland, 256> islands( capacity );

	int count = 0;
	RnStackArray<RnBody*, 256> stack( bodyCount ), members;
	stack.clear();
	RnStackArray<RnContact*, 256> constraints;
	RnStackArray<RnJoint*, 256> links;

	for ( RnBody** slot = activeBodies.first; slot != activeBodies.last; ++slot )
	{
		RnBody* root = *slot;
		if ( !root )
			continue;

		root->activeIndex = -1;

		if ( root->islandStamp > previous )
			continue;

		++islandStamp;
		members.clear();
		constraints.clear();
		links.clear();

		auto visit = [&]( RnBody* body )
		{
			if ( body->islandStamp == islandStamp )
				return;

			body->islandStamp = islandStamp;
			members.PushBack( body );

			if ( body->type != RnBodyType::Static )
				stack.PushBack( body );
		};
		visit( root );

		while ( !stack.empty() )
		{
			RnBody* body = stack.back();
			stack.pop_back();
			body->asleep = false;

			for ( RnContactEdge* edge = body->contacts; edge; edge = edge->next )
			{
				RnContact* contact = edge->contact;

				if ( contact->islandStamp == islandStamp ||
				     ( body->type != RnBodyType::Dynamic && edge->other->type != RnBodyType::Dynamic ) )
					continue;
				ActivateContact( contact );

				if ( !contact->IsTouching() || contact->shapes[0]->IsSensor() || contact->shapes[1]->IsSensor() )
					continue;

				contact->islandStamp = islandStamp;
				constraints.PushBack( contact );
				visit( edge->other );
			}

			for ( RnJointEdge* edge = body->joints; edge; edge = edge->next )
			{
				RnJoint* joint = edge->joint;

				if ( !joint->enabled || joint->islandStamp == islandStamp ||
				     ( body->type != RnBodyType::Dynamic && edge->other->type != RnBodyType::Dynamic ) )
					continue;
				joint->islandStamp = islandStamp;
				links.PushBack( joint );
				visit( edge->other );
			}
		}

		islands[count++].Allocate( int( members.size() ), members.data(), int( links.size() ), links.data(),
		                           int( constraints.size() ), constraints.data() );
	}

	activeBodies.clear();
	sample.islands.current = count;
	sample.islands.peak = std::max( count, sample.islands.peak );
	RecordTime( sample.buildIslands, start );
	RunTasks( executor, count, [&]( int i )
	{
		islands[i].Solve( dt, velocityIterations, positionIterations, gravity, autoSleeping );
	} );

	while ( count )
	{
		RnIsland& island = islands[--count];
		island.MoveProxies();

		for ( int i = 0; !island.asleep && i < island.bodyCount; ++i )
		{
			RnBody* body = island.bodies[i];
			ActivateBody( body );

			if ( !continuousCollision || !body->allowTOI || body->type == RnBodyType::Static )
				continue;

			RnQuaternion a = body->sweepOrientation;
			RnQuaternion b = body->transform.orientation;

			if ( a.Dot( b ) < 0 )
				b = { -b.x, -b.y, -b.z, -b.w };

			// Double the quaternion difference before multiplication.
			RnQuaternion delta{ 2*(b.x-a.x), 2*(b.y-a.y), 2*(b.z-a.z), 2*(b.w-a.w) };
			RnQuaternion rotation = delta * a.Conjugate();
			float angular = RnVector3{ rotation.x, rotation.y, rotation.z }.Length();
			float motion = (body->worldMassCenter - body->sweepCenter).Length() +
				std::min( angular * body->maxMotionRadius, body->maxMotionRadius - body->minMotionRadius );

			if ( motion > 0.5f * body->minMotionRadius && !body->HasJointPreventingContinuousCollision() )
			{
				if ( body->type == RnBodyType::Kinematic )
				{
					toiKinematics.PushBack( body );
				}
				else
				{
					body->queuedForTOI = true;
					toiBodies.PushBack( body );
				}
			}
		}

		island.Free( sample );
	}

	for ( RnWorldSample::Timing& stage : sample.island )
		stage.peak = std::max( stage.current, stage.peak );
}

// Taskflow worker and runtime wrappers for the loop below.
void RnWorld::SolveTOI( float dt )
{
	sample.toiBodies.current = sample.toiPasses.current = 0;

	for ( RnBody** k = toiKinematics.first; k != toiKinematics.last; ++k )
		for ( RnContactEdge* edge = (*k)->contacts; edge; edge = edge->next )
		{
			RnBody* body = edge->other;
			RnContact* contact = edge->contact;

			if ( body->type != RnBodyType::Dynamic || body->queuedForTOI || !body->allowTOI ||
			     body->HasJointPreventingContinuousCollision() || contact->type != RnContactType::Convex ||
			     contact->shapes[0]->IsSensor() || contact->shapes[1]->IsSensor() )
				continue;

			if ( body->asleep )
				body->ResetSweep();

			body->queuedForTOI = true;
			toiBodies.PushBack( body );
		}

	toiKinematics.clear();

	if ( !continuousCollision || toiBodies.first == toiBodies.last )
		return;

	sample.toiBodies.current = int( toiBodies.last - toiBodies.first );

	for ( int pass = 0; pass < 4 && toiBodies.first != toiBodies.last; ++pass )
	{
		++sample.toiPasses.current;
		int count = int( toiBodies.last - toiBodies.first );
		RunTasks( executor, count, [&]( int i ) { toiBodies[i]->SolveTOI( dt, pass == 0 ); } );

		for ( int i = count - 1; i >= 0; --i )
		{
			RnBody* body = toiBodies[i];

			for ( RnContactEdge* edge = body->contacts; edge; edge = edge->next )
			{
				if ( !body->IsTOIPartner( edge ) )
					continue;

				RnContact* contact = edge->contact;
				int flags = contact->touchFlags;
				contact->touchFlags = 0;

				if ( ( flags & 6 ) == 4 )
					RnEvent::TouchBegin.Emit( this, contact );
				else if ( ( flags & 6 ) == 2 )
					RnEvent::TouchEnd.Emit( this, contact );
			}

			body->MoveProxies();

			if ( body->sweepFraction > 1 - 100 * FLT_EPSILON )
			{
				body->queuedForTOI = false;
				toiBodies[i] = *--toiBodies.last;
			}
		}

		BuildNewContacts();
	}

	for ( RnBody** entry = toiBodies.first; entry != toiBodies.last; ++entry )
	{
		(*entry)->Backup();
		(*entry)->queuedForTOI = false;
	}

	toiBodies.clear();

	for ( RnWorldSample::Count* counter : { &sample.toiBodies, &sample.toiPasses } )
		counter->peak = std::max( counter->current, counter->peak );
}

void RnWorld::Step( float dt, int velocityIterations, int positionIterations )
{
	if ( !( dt > 0 ) || bodies.next == &bodies )
		return;

	unsigned long long start = rnGetTicks();
	sample.velocityIterations = std::max( 0, velocityIterations );
	sample.positionIterations = std::max( 0, positionIterations );
	unsigned long long stage = rnGetTicks();
	BuildNewContacts();
	RecordTime( sample.buildContacts, stage );
	stage = rnGetTicks();
	Collide();
	RecordTime( sample.collide, stage );
	stage = rnGetTicks();
	Solve( dt, sample.velocityIterations, sample.positionIterations );
	RecordTime( sample.solve, stage );
	stage = rnGetTicks();
	BuildNewContacts();
	RecordTime( sample.rebuildContacts, stage );
	stage = rnGetTicks();
	SolveTOI( dt );
	RecordTime( sample.solveTOI, stage );
	RecordTime( sample.step, start );
}

template <>
RnListNode<RnBody>::~RnListNode()
{
}

template <>
RnListNode<RnJoint>::~RnListNode()
{
}

template <>
RnListNode<RnContact>::~RnListNode()
{
}

RnVehicle* RnWorld::AddVehicle( const RnVehicleDesc& desc )
{
	if ( !desc.IsValid() )
		return nullptr;

	RnVehicle* vehicle = RegisterJoint( *this, new RnVehicle( this, desc ) );
	vehicles.PushBack( vehicle );
	return vehicle;
}

RnWheelJoint* RnWorld::AddWheelJoint( RnBody* a, const RnTransform& frameA, RnBody* b, const RnTransform& frameB, bool collide )
{
	if ( !a || !b || a == b || a->world != this || b->world != this )
		return nullptr;

	return RegisterJoint( *this, new RnWheelJoint( this, a, frameA, b, frameB, collide ) );
}

RnWheelJoint* RnWorld::AddWheelJoint( RnBody* a, RnBody* b, const RnVector3& anchor, const RnVector3& left, const RnVector3& up, bool collide )
{
	if ( !a || !b )
		return nullptr;

	RnQuaternion rotation = WheelBasis( left, up );
	return AddWheelJoint( a, LocalFrame( a, anchor, rotation ), b, LocalFrame( b, anchor, rotation ), collide );
}
