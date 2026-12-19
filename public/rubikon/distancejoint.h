//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#pragma once

#include "joint.h"

class RnDistanceJoint : public RnJoint
{
public:
	RnDistanceJoint( RnWorld* owner, RnBody* a, const RnTransform& frameA,
	                 RnBody* b, const RnTransform& frameB, bool collide );
	~RnDistanceJoint() override;

	float GetConstraintForce( float dt ) const override;
	float GetConstraintTorque( float dt ) const override;
	int LoadVelocityConstraints( unsigned char* buffer, RnVector3* velocities, int indexA, int indexB, float dt ) override;

	int SolveVelocityConstraints( unsigned char* buffer, RnVector3* velocities ) override;
	int SaveVelocityConstraints( unsigned char* buffer ) override;
	bool ProjectPositionConstraints() override;
	void ResetLambdas() override;

	void SetLength( float value );
	float GetLength() const;
	void EnableSpring();
	void DisableSpring();
	bool IsSpringEnabled() const;
	void SetSpringFrequency( float value );
	float GetSpringFrequency() const;
	void SetSpringDampingRatio( float value );
	float GetSpringDampingRatio() const;
	void SetSpringStiffnessAndDamping( float stiffness, float damping );
	bool IsSpringAbsolute() const;
	float GetSpringStiffness() const;
	float GetSpringDamping() const;
	void SetSpringOnlyStretch( bool value );
	bool IsSpringOnlyStretch() const;
	void SetRelativeDamping( float value );
	float GetRelativeDamping() const;
	void EnableSpringLimit();
	void DisableSpringLimit();
	bool IsSpringLimitEnabled() const;
	void SetSpringLimit( const RnLimit& value );
	RnLimit GetSpringLimit() const;
	float GetLimitForce( float dt ) const;

private:
	void WakeBodies();

public:
	float length;
	bool springEnabled = false;
	float frequency = 0;
	float dampingRatio = 0;
	bool absolute = false;
	bool onlyStretch = false;
	float stiffness = 0;
	float damping = 0;
	float relativeDamping = 0;
	bool limitEnabled = false;
	RnLimit limit = {};
	float lambda = 0;
	float lowerLambda = 0;
	float upperLambda = 0;
	RnVector3 dampingLambda = {};
};
