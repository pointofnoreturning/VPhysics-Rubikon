//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#include "island.h"
#include "rubikon/body.h"
#include "rubikon/contact.h"
#include "rubikon/rnmath.inl"
#include "rubikon/joint.h"
#include "timer.h"
#include "rubikon/world.h"
#include <new>

template<class T>
static T* AllocateArray( std::size_t count )
{
	if ( !count )
		return nullptr;

	T* data = static_cast<T*>( rnAlignedAlloc( count * sizeof(T), 16 ) );
	if ( !data )
		throw std::bad_alloc();

	return data;
}

template<class T>
static void Release( T*& data )
{
	rnAlignedFree( data );
	data = nullptr;
}

static void CheckSleep( RnIsland& island, float dt )
{
	constexpr float linearTolerance = 0.4f, angularTolerance = RnGeometryMath::Radians( 4 );
	float minimum = FLT_MAX;

	for ( int i = 0; i < island.bodyCount; ++i )
	{
		RnBody& body = *island.bodies[i];

		if ( body.type == RnBodyType::Static )
			continue;

		if ( body.allowSleep && body.linearVelocity.Dot( body.linearVelocity ) <= linearTolerance * linearTolerance &&
		     body.angularVelocity.Dot( body.angularVelocity ) <= angularTolerance * angularTolerance )
			body.sleepTime += dt;
		else
			body.sleepTime = 0;

		minimum = std::min( minimum, body.sleepTime );
	}

	if ( minimum <= 0.5f )
		return;

	// The world handles deactivation after the island jobs finish.
	for ( int i = 0; i < island.bodyCount; ++i )
	{
		RnBody& body = *island.bodies[i];

		if ( body.type != RnBodyType::Static )
			body.linearVelocity = body.angularVelocity = {};

		body.asleep = true;
		body.sleepTime = 0;
		body.force = body.torque = {};
		body.ResetSweep();
	}

	island.asleep = true;
}

RnIsland::RnIsland() = default;

void RnIsland::Allocate( int nb, RnBody** bodyList, int nj, RnJoint** jointList, int nc, RnContact** contactList )
try
{
	bodyCount = nb;
	bodies = AllocateArray<RnBody*>( nb );

	for ( int i = 0; i < nb; ++i )
	{
		bodies[i] = bodyList[i];
		bodies[i]->islandIndex = i;
	}

	velocities = AllocateArray<RnVector3>( 2ull * nb );

	if ( nj > 0 )
	{
		jointCount = nj;
		joints = AllocateArray<RnJoint*>( nj );
		jointIndices = AllocateArray<Pair>( nj );

		for ( int i = 0; i < nj; ++i )
		{
			joints[i] = jointList[i];
			RnBody* (&ends)[2] = joints[i]->bodies;
			jointIndices[i] = { ends[0]->islandIndex, ends[1]->islandIndex };
		}

		jointBuffer = AllocateArray<unsigned char>( std::size_t(nj) * RnJoint::GetMaxConstraintSize() );
	}

	if ( nc > 0 )
	{
		contactCount = nc;
		contacts = AllocateArray<RnContact*>( nc );
		contactIndices = AllocateArray<Pair>( nc );
		std::size_t manifolds = 0;
		int front = 0, back = nc;

		for ( int i = 0; i < nc; ++i )
		{
			RnContact* contact = contactList[i];
			manifolds += contact->manifolds.Count();

			RnBody* (&ends)[2] = contact->bodies;
			bool dynamic = ends[0]->type == RnBodyType::Dynamic && ends[1]->type == RnBodyType::Dynamic;
			int slot = dynamic ? front++ : --back;
			contacts[slot] = contact;
			contactIndices[slot] = { ends[0]->islandIndex, ends[1]->islandIndex };
		}

		contactBuffer = AllocateArray<unsigned char>( manifolds * RnContact::GetMaxConstraintSize() );
	}
}
catch ( const std::bad_alloc& )
{
	RnWorldSample unused{};
	Free( unused );
	throw;
}

void RnIsland::Free( RnWorldSample& sample )
{
	for ( int i = 0; i < StageCount; ++i )
		sample.island[i].current += milliseconds[i];

	Release( contactBuffer );
	Release( contactIndices );
	Release( contacts );
	contactCount = 0;
	Release( jointBuffer );
	Release( jointIndices );
	Release( joints );
	jointCount = 0;
	Release( velocities );
	Release( bodies );
	bodyCount = 0;
}

void RnIsland::Solve( float dt, int velocityIterations, int positionIterations, const RnVector3& gravity, bool allowSleep )
{
	unsigned long long start = rnGetTicks();

	for ( int i = 0; i < bodyCount; ++i )
	{
		RnBody& body = *bodies[i];
		velocities[2*i] = body.IntegrateForces( gravity, dt );
		body.force = {};
		velocities[2*i+1] = body.IntegrateTorques( dt );
		body.torque = {};
	}

	milliseconds[Forces] += rnTicksToMilliSeconds( rnGetTicks() - start );

	start = rnGetTicks();
	unsigned char* joint = jointBuffer;

	for ( int i = 0; i < jointCount; ++i )
		joint += joints[i]->LoadVelocityConstraints( joint, velocities, jointIndices[i].a, jointIndices[i].b, dt );

	unsigned char* contact = contactBuffer;

	for ( int i = 0; i < contactCount; ++i )
		contact += contacts[i]->LoadVelocityConstraints( contact, velocities, contactIndices[i].a, contactIndices[i].b, dt, true );

	milliseconds[Load] += rnTicksToMilliSeconds( rnGetTicks() - start );

	start = rnGetTicks();

	for ( int pass = 0; pass < velocityIterations; ++pass )
	{
		joint = jointBuffer;

		for ( int i = 0; i < jointCount; ++i )
			joint += joints[i]->SolveVelocityConstraints( joint, velocities );

		contact = contactBuffer;

		for ( int i = 0; i < contactCount; ++i )
			contact += contacts[i]->SolveVelocityConstraints( contact, velocities );
	}

	milliseconds[Velocity] += rnTicksToMilliSeconds( rnGetTicks() - start );

	start = rnGetTicks();
	joint = jointBuffer;

	for ( int i = 0; i < jointCount; ++i )
		joint += joints[i]->SaveVelocityConstraints( joint );

	contact = contactBuffer;

	for ( int i = 0; i < contactCount; ++i )
		contact += contacts[i]->SaveVelocityConstraints( contact );

	milliseconds[Save] += rnTicksToMilliSeconds( rnGetTicks() - start );

	start = rnGetTicks();

	for ( int i = 0; i < bodyCount; ++i )
		if ( bodies[i]->type != RnBodyType::Static )
			bodies[i]->IntegrateVelocities( velocities[2*i], velocities[2*i+1], dt );

	milliseconds[Integrate] += rnTicksToMilliSeconds( rnGetTicks() - start );

	start = rnGetTicks();

	for ( int pass = 0; pass < positionIterations; ++pass )
	{
		for ( int i = 0; i < jointCount; ++i )
			joints[i]->ProjectPositionConstraints();

		for ( int i = 0; i < contactCount; ++i )
			contacts[i]->ProjectPositionConstraints( 0.1f );
	}

	milliseconds[Position] += rnTicksToMilliSeconds( rnGetTicks() - start );

	if ( allowSleep )
	{
		start = rnGetTicks();
		CheckSleep( *this, dt );
		milliseconds[Sleep] += rnTicksToMilliSeconds( rnGetTicks() - start );
	}
}

void RnIsland::MoveProxies()
{
	unsigned long long start = rnGetTicks();

	for ( int i = 0; i < bodyCount; ++i )
		if ( bodies[i]->type != RnBodyType::Static )
			bodies[i]->MoveProxies();

	milliseconds[Proxies] += rnTicksToMilliSeconds( rnGetTicks() - start );
}
