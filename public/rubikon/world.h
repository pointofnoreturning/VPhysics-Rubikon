//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#pragma once

#include "array.h"
#include "graphedge.h"
#include "dynamictree.h"

namespace tf { class Executor; }
struct RnWorldSample
{
	struct Timing
	{
		float current, peak;
	};
	struct Count
	{
		int current, peak;
	};
	int velocityIterations = 0, positionIterations = 0;
	Timing step{}, buildContacts{}, collide{}, solve{};
	Count islands{};
	Timing buildIslands{};
	Timing island[8] = {};
	Timing rebuildContacts{}, solveTOI{};
	Count toiBodies{}, toiPasses{};
};
struct RnFilter;
struct RnProxyPair;
class RnGeometry;
class RnBroadphase;

class IRnSource1Callbacks
{
protected:
	~IRnSource1Callbacks() = default;

public:
	virtual bool ShouldCollide( RnBody* a, RnBody* b ) = 0;
	virtual void OnStartTouch( RnContact* )
	{
	}
	virtual void OnEndTouch( RnContact* )
	{
	}
};
class RnVehicleDesc;
class RnVehicle;
class RnSphericalJoint;
class RnDistanceJoint;
class RnRigidJoint;
class RnRevoluteJoint;
class RnPrismaticJoint;
class RnWheelJoint;
class RnPulleyJoint;

class RnWorld
{
public:
	RnWorld( tf::Executor* executor );
	~RnWorld();
	RnWorld( const RnWorld& ) = delete;
	RnWorld& operator=( const RnWorld& ) = delete;

	void EnableAutoSleeping( bool enabled );
	RnBody* AddBody();
	void RemoveJoint( RnJoint* joint );
	void DisableJoint( RnJoint* joint );
	const RnArray<RnContact*>& GetActiveContactList() const;
	const RnWorldSample& GetSample() const;
	void DeactivateBody( RnBody* body );
	void ActivateContact( RnContact* contact );
	void DeactivateContact( RnContact* contact );
	void RemoveContact( RnContact* contact, bool wake );
	void RemoveBody( RnBody* body );
	RnSphericalJoint* AddSphericalJoint( RnBody* a, const RnTransform& frameA, RnBody* b, const RnTransform& frameB, bool collide );

	RnSphericalJoint* AddSphericalJoint( RnBody* a, RnBody* b, const RnVector3& anchor, bool collide );
	RnDistanceJoint* AddDistanceJoint( RnBody* a, const RnTransform& frameA, RnBody* b, const RnTransform& frameB, bool collide );

	RnDistanceJoint* AddDistanceJoint( RnBody* a, RnBody* b, const RnVector3& anchor, bool collide );
	RnRevoluteJoint* AddRevoluteJoint( RnBody* a, const RnTransform& frameA, RnBody* b, const RnTransform& frameB, bool collide, bool block );

	RnRevoluteJoint* AddRevoluteJoint( RnBody* a, RnBody* b, const RnVector3& anchor, const RnVector3& axis, bool collide, bool block );

	RnPrismaticJoint* AddPrismaticJoint( RnBody* a, const RnTransform& frameA, RnBody* b, const RnTransform& frameB, bool collide, bool block );

	RnPrismaticJoint* AddPrismaticJoint( RnBody* a, RnBody* b, const RnVector3& anchor, const RnVector3& axis, bool collide, bool block );

	RnRigidJoint* AddRigidJoint( RnBody* a, const RnTransform& frameA, RnBody* b, const RnTransform& frameB, bool collide, bool block );

	RnRigidJoint* AddRigidJoint( RnBody* a, RnBody* b, const RnVector3& anchor, bool collide, bool block );
	void EnableJoint( RnJoint* joint );
	RnPulleyJoint* AddPulleyJoint( RnBody* a, const RnTransform& frameA, const RnVector3& groundA, RnBody* b, const RnTransform& frameB, const RnVector3& groundB, float ratio, bool rigid, bool collide );

	RnPulleyJoint* AddPulleyJoint( RnBody* a, const RnVector3& anchorA, const RnVector3& groundA, RnBody* b, const RnVector3& anchorB, const RnVector3& groundB, float ratio, bool rigid, bool collide );

	void RemoveContacts( RnBody* a, RnBody* b );
	bool VerifyActiveContacts();
	bool VerifyActiveBodies();
	void ActivateBody( RnBody* body );
	RnRayCastCallback CastRay( const RnVector3& start, const RnVector3& end ) const;
	RnRayCastCallback CastRay( const RnVector3& start, const RnVector3& end, RnFilter filter, unsigned int trees ) const;

	RnShapeCastCallback CastShape( const RnTransform& start, const RnVector3& end, const RnGeometry& geometry ) const;

	RnShapeCastCallback CastShape( const RnTransform& start, const RnVector3& end, const RnGeometry& geometry, RnFilter filter, unsigned int trees ) const;

	void Query( RnArray<RnShape*>& results, const RnBounds3& bounds ) const;
	void Query( RnArray<RnShape*>& results, const RnBounds3& bounds, RnFilter filter, unsigned int trees ) const;
	void BuildNewContacts();
	void Collide();
	void Solve( float dt, int velocityIterations, int positionIterations );
	void SolveTOI( float dt );
	void Step( float dt, int velocityIterations, int positionIterations );

	RnVehicle* AddVehicle( const RnVehicleDesc& desc );
	RnWheelJoint* AddWheelJoint( RnBody* a, const RnTransform& frameA, RnBody* b, const RnTransform& frameB, bool collide );

	RnWheelJoint* AddWheelJoint( RnBody* a, RnBody* b, const RnVector3& anchor, const RnVector3& left, const RnVector3& up, bool collide );

	tf::Executor* executor;
	bool autoSleeping = true;
	bool continuousCollision = false;
	RnVector3 gravity = { 0, -10, 0 };
	RnBroadphase* broadphase = nullptr;
	int bodyCount = 0;
	RnListNode<RnBody> bodies;
	int jointCount = 0;
	RnListNode<RnJoint> joints;
	int contactCount = 0;
	RnListNode<RnContact> contacts;
	RnArray<RnVehicle*> vehicles;
	unsigned long long islandStamp = 0;
	RnArray<RnContact*> activeContacts;
	RnArray<RnBody*> activeBodies;

	RnArray<RnBody*> toiBodies;
	RnArray<RnBody*> toiKinematics;
	RnWorldSample sample;
	IRnSource1Callbacks* callbacks = nullptr;

	unsigned char reserved1a0[8]{};
};
