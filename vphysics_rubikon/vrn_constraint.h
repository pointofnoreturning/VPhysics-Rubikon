//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#pragma once
#include "tier1/strtools.h"
#include "datamap.h"

#include "vrn_object.h"

#include "vphysics/constraints.h"

class RnJoint;

enum constraintType_t : int { ConstraintNone, ConstraintRagdoll, ConstraintHinge, ConstraintFixed,
	ConstraintBallsocket, ConstraintSliding, ConstraintPulley, ConstraintLength };

class vphysics_save_constraint_t
{
public:
	union
	{
		constraint_ballsocketparams_t ball;
		constraint_ragdollparams_t ragdoll;
		constraint_hingeparams_t hinge;
		constraint_fixedparams_t fixed;
		constraint_slidingparams_t sliding;
		constraint_pulleyparams_t pulley;
		constraint_lengthparams_t length;
	};
	vphysics_save_constraint_t()
		: ball{}
	{
	}
	vphysics_save_constraint_t( const vphysics_save_constraint_t& other )
	{
		memcpy( static_cast<void*>( this ), &other, sizeof( *this ) );
	}
	vphysics_save_constraint_t& operator=( const vphysics_save_constraint_t& other )
	{
		memmove( static_cast<void*>( this ), &other, sizeof( *this ) );
		return *this;
	}
};

class vphysics_save_cphysicsconstraint_t
{
public:
	constraintType_t constraintType;
	IPhysicsConstraintGroup* pGroup;
	IPhysicsObject* pObjReference;
	IPhysicsObject* pObjAttached;
	DECLARE_SIMPLE_DATADESC();
};

class CPhysicsConstraint final : public IPhysicsConstraint, public IVRnListenerAttachment
{
public:
	CPhysicsConstraint( CPhysicsEnvironment* env, IPhysicsObject* first, IPhysicsObject* second, constraintType_t kind, RnJoint* existing, void* gameData );
	~CPhysicsConstraint() override;

	void			Activate() override;
	void			Deactivate() override;

	void			SetGameData( void* gameData ) override;
	void*			GetGameData() const override;

	IPhysicsObject*	GetReferenceObject() const override;
	IPhysicsObject*	GetAttachedObject() const override;

	void			SetLinearMotor( float speed, float maxLinearImpulse ) override;
	void			SetAngularMotor( float rotSpeed, float maxAngularImpulse ) override;

	void			UpdateRagdollTransforms( const matrix3x4_t& constraintToReference, const matrix3x4_t& constraintToAttached ) override;
	bool			GetConstraintTransform( matrix3x4_t* pConstraintToReference, matrix3x4_t* pConstraintToAttached ) const override;
	bool			GetConstraintParams( constraint_breakableparams_t* pParams ) const override;

	void			OutputDebugInfo() override;
	static void UpdateRagdollContinuous( RnBody* body );
	void OnVRnObjectDetached( CPhysicsObject*, bool ) override;
	void OnGroupDeleted( IPhysicsConstraintGroup* deletedGroup );
	void DestroyConstraint();
	void WriteToTemplate( vphysics_save_cphysicsconstraint_t& header, vphysics_save_constraint_t& saved ) const;
	void SetGroup( IPhysicsConstraintGroup* newGroup );
	void InitialiseRagdoll( IPhysicsConstraintGroup* newGroup, constraint_ragdollparams_t const& settings );
	void InitialiseHinge( IPhysicsConstraintGroup* newGroup, constraint_hingeparams_t const& settings );
	void InitialiseSliding( IPhysicsConstraintGroup* newGroup, constraint_slidingparams_t const& settings );
	void InitialiseBallsocket( IPhysicsConstraintGroup* newGroup, constraint_ballsocketparams_t const& settings );
	void InitialisePulley( IPhysicsConstraintGroup* newGroup, constraint_pulleyparams_t const& settings );
	void InitialiseFixed( IPhysicsConstraintGroup* newGroup, constraint_fixedparams_t const& settings );
	void InitialiseLength( IPhysicsConstraintGroup* newGroup, constraint_lengthparams_t const& settings );
	bool PostSimulation( float dt );

	CVRnTrackedObject reference, attached;
	RnJoint* joint;
	constraintType_t type;
	IPhysicsConstraintGroup* group = nullptr;
	void* data;
	CPhysicsEnvironment* environment;
	RnWorld* world;
	vphysics_save_constraint_t params{};
};

bool ExceedsLinearLimit( CPhysicsObject const* arg0, float arg1, float arg2, float arg3 );
