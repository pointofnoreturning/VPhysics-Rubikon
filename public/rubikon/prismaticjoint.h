//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#pragma once

#include "joint.h"

struct RnLinearMotor1
{
	float speed, maxForce;
};

class RnPrismaticJoint : public RnJoint
{
public:
	RnPrismaticJoint( RnWorld* owner, RnBody* a, const RnTransform& frameA,
	                 RnBody* b, const RnTransform& frameB, bool collide );
	~RnPrismaticJoint() override;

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
	RnLinearMotor1 GetLinearMotor() const;
	void SetLinearMotor( const RnLinearMotor1& value );
	void SetMotorFriction( float friction );
	float GetMotorForce( float dt ) const;
	void EnableLimit();
	void DisableLimit();
	bool IsLimitEnabled() const;
	RnLimit GetLimit() const;
	void SetLimit( const RnLimit& value );
	float GetTranslation() const;
	float GetLimitForce( float dt ) const;

private:
	void WakeBodies();

public:
	bool motorEnabled = false;
	RnLinearMotor1 motor = {};
	bool limitEnabled = false;
	RnLimit limit = {};
	float motorLambda = 0;
	float lowerLambda = 0, upperLambda = 0;
	float xLambda = 0, yLambda = 0;
	RnVector3 angularLambda = {};
};

class RnPrismaticBlockJoint : public RnPrismaticJoint
{
public:
	RnPrismaticBlockJoint( RnWorld* owner, RnBody* a, const RnTransform& frameA,
	                      RnBody* b, const RnTransform& frameB, bool collide );
	~RnPrismaticBlockJoint() override;
	bool IsBlockSolved() const override;
	int LoadVelocityConstraints( unsigned char* buffer, RnVector3* velocities, int indexA, int indexB, float dt ) override;

	int SolveVelocityConstraints( unsigned char* buffer, RnVector3* velocities ) override;
	int SaveVelocityConstraints( unsigned char* buffer ) override;
	bool ProjectPositionConstraints() override;
};
