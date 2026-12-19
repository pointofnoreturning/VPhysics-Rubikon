//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#pragma once

#include "joint.h"

class RnPulleyJoint : public RnJoint
{
public:
	RnPulleyJoint( RnWorld* owner, RnBody* a, const RnTransform& frameA, const RnVector3& groundA,
	               RnBody* b, const RnTransform& frameB, const RnVector3& groundB, float ratio, bool rigid, bool collide );
	~RnPulleyJoint() override;

	float GetConstraintForce( float dt ) const override;
	float GetConstraintTorque( float dt ) const override;
	int LoadVelocityConstraints( unsigned char* buffer, RnVector3* velocities, int indexA, int indexB, float dt ) override;

	int SolveVelocityConstraints( unsigned char* buffer, RnVector3* velocities ) override;
	int SaveVelocityConstraints( unsigned char* buffer ) override;
	void ResetLambdas() override;
	bool ProjectPositionConstraints() override;

	void SetFrequency( float value );
	float GetFrequency() const;
	void SetDampingRatio( float value );
	float GetDampingRatio() const;
	RnVector3 GetGround1() const;
	RnVector3 GetGround2() const;
	void SetGround1( const RnVector3& value );
	void SetGround2( const RnVector3& value );
	float GetRatio() const;
	float GetMaxForce() const;
	void SetMaxForce( float value );
	bool IsRigid() const;
	float GetRestLength1() const;
	float GetRestLength2() const;
	void SetRestLength1( float value );
	void SetRestLength2( float value );
	float GetLinearConstraintImpulse() const;

	RnVector3 ground1, ground2;
	float restLength1, restLength2;
	float ratio;
	float maxForce = 0;
	float frequency = 0;
	float dampingRatio = 0;
	float lambda = 0;
	bool rigid;
};

float rnPulleyAxis( RnVector3& axis, const RnVector3& point, const RnVector3& ground );
