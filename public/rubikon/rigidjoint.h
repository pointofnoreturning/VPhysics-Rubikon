//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#pragma once

#include "joint.h"

#include <cfloat>

class RnRigidJoint : public RnJoint
{
public:
	RnRigidJoint( RnWorld* owner, RnBody* a, const RnTransform& frameA,
	                 RnBody* b, const RnTransform& frameB, bool collide );
	~RnRigidJoint() override;

	float GetConstraintForce( float dt ) const override;
	float GetConstraintTorque( float dt ) const override;
	int LoadVelocityConstraints( unsigned char* buffer, RnVector3* velocities, int indexA, int indexB, float dt ) override;

	int SolveVelocityConstraints( unsigned char* buffer, RnVector3* velocities ) override;
	int SaveVelocityConstraints( unsigned char* buffer ) override;
	bool ProjectPositionConstraints() override;
	void ResetLambdas() override;

	bool ShouldDisableContinuousCollisionDetection() const override;
	void SetRelativeTransform( const RnTransform& value );
	RnTransform GetRelativeTransform() const;
	void SetAngularFrequency( float value );
	float GetAngularFrequency() const;
	void SetAngularDampingRatio( float value );
	float GetAngularDampingRatio() const;
	void SetMaxTorque( float value );
	float GetMaxTorque() const;
	bool IsAngularSpring() const;
	void SetLinearFrequency( float value );
	float GetLinearFrequency() const;
	void SetLinearDampingRatio( float value );
	float GetLinearDampingRatio() const;
	void SetMaxForce( float value );
	float GetMaxForce() const;
	bool IsLinearSpring() const;

private:
	void WakeBodies();
	void SetParameter( float& field, float value, RnVector3* impulse = nullptr );

public:
	RnTransform relative = { {}, { 0,0,0,1 } };
	float angularFrequency = 0;
	float angularDampingRatio = 0;
	float maxTorque = FLT_MAX;
	float linearFrequency = 0;
	float linearDampingRatio = 0;
	float maxForce = FLT_MAX;
	RnVector3 angularLambda = {};
	RnVector3 linearLambda = {};
};

class RnRigidBlockJoint : public RnRigidJoint
{
public:
	RnRigidBlockJoint( RnWorld* owner, RnBody* a, const RnTransform& frameA,
	                      RnBody* b, const RnTransform& frameB, bool collide );
	~RnRigidBlockJoint() override;
	bool IsBlockSolved() const override;
	int LoadVelocityConstraints( unsigned char* buffer, RnVector3* velocities, int indexA, int indexB, float dt ) override;

	int SolveVelocityConstraints( unsigned char* buffer, RnVector3* velocities ) override;
	int SaveVelocityConstraints( unsigned char* buffer ) override;
	bool ProjectPositionConstraints() override;

private:
	bool UseBlock() const;
};
