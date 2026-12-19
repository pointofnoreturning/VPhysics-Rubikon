//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#pragma once

#include "joint.h"

struct RnAngularMotor3
{
	RnVector3 speed;
	float maxTorque;
};

class RnSphericalJoint : public RnJoint
{
public:
	RnSphericalJoint( RnWorld* owner, RnBody* a, const RnTransform& frameA,
	                  RnBody* b, const RnTransform& frameB, bool collide );
	~RnSphericalJoint() override;

	float GetConstraintForce( float dt ) const override;
	float GetConstraintTorque( float dt ) const override;
	int LoadVelocityConstraints( unsigned char* buffer, RnVector3* velocities, int indexA, int indexB, float dt ) override;

	int SolveVelocityConstraints( unsigned char* buffer, RnVector3* velocities ) override;
	int SaveVelocityConstraints( unsigned char* buffer ) override;
	bool ProjectPositionConstraints() override;
	void ResetLambdas() override;

	void EnableMotor();
	void DisableMotor();
	bool IsMotorEnabled() const;
	const RnAngularMotor3& GetAngularMotor() const;
	void SetAngularMotor( const RnAngularMotor3& value );
	void SetMotorFriction( float friction );
	float GetMotorTorque( float dt ) const;
	void EnableTwistLimit();
	void DisableTwistLimit();
	bool IsTwistLimitEnabled() const;
	RnLimit GetTwistLimit() const;
	void SetTwistLimit( const RnLimit& value );
	float GetTwistAngle() const;
	float GetTwistLimitTorque( float dt ) const;
	void EnableSwingLimit();
	void DisableSwingLimit();
	bool IsSwingLimitEnabled() const;
	float GetSwingLimit() const;
	void SetSwingLimit( float angle );
	float GetSwingAngle() const;
	float GetSwingLimitTorque( float dt ) const;

private:
	void WakeBodies();

public:
	bool motorEnabled = false;
	RnAngularMotor3 motor = {};
	bool twistEnabled = false;
	RnLimit twist = { -RnGeometryMath::Pi, RnGeometryMath::Pi };
	bool swingEnabled = false;
	float swing = RnGeometryMath::HalfPi;
	RnVector3 motorLambda = {};
	float lowerLambda = 0, upperLambda = 0;
	float swingLambda = 0;
	RnVector3 linearLambda = {};
};
