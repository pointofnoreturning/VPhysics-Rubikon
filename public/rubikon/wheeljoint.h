//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#pragma once

#include "joint.h"

class RnVehicle;
enum class RnWheelSteeringMotorMode : int { Disabled, Position, Velocity };

class RnWheelJoint : public RnJoint
{
public:
	RnWheelJoint( RnWorld* owner, RnBody* a, const RnTransform& frameA,
	              RnBody* b, const RnTransform& frameB, bool collide );
	~RnWheelJoint() override;

	float GetConstraintForce( float dt ) const override;
	float GetConstraintTorque( float dt ) const override;
	int LoadVelocityConstraints( unsigned char* buffer, RnVector3* velocities, int ia, int ib, float dt ) override;

	int SolveVelocityConstraints( unsigned char* buffer, RnVector3* velocities ) override;
	int SaveVelocityConstraints( unsigned char* buffer ) override;
	bool ProjectPositionConstraints() override;
	void ResetLambdas() override;
	void Reset();

	void SetSuspensionFrequency( float value );
	float GetSuspensionFrequency() const;
	void SetSuspensionDampingRatio( float value );
	float GetSuspensionDampingRatio() const;
	void SetSuspensionRestLoad( float value );
	float GetSuspensionRestLoad() const;
	void SetSuspensionHeightOffset( float value );
	float GetSuspensionHeightOffset() const;
	void EnableSuspensionLimit( bool value );
	bool IsSuspensionLimitEnabled() const;
	void SetSuspensionLimit( RnLimit const& value );
	RnLimit GetSuspensionLimit() const;
	float GetSuspensionOffset() const;
	void SetSteeringMotorMode( RnWheelSteeringMotorMode value );
	RnWheelSteeringMotorMode GetSteeringMotorMode() const;
	void SetSteeringMotorFrequency( float value );
	float GetSteeringMotorFrequency() const;
	void SetSteeringMotorDampingRatio( float value );
	float GetSteeringMotorDampingRatio() const;
	void SetSteeringMotorTargetAngle( float value );
	float GetSteeringMotorTargetAngle() const;
	void SetSteeringMotorTargetVelocity( float value );
	float GetSteeringMotorTargetVelocity() const;
	void SetSteeringMotorMaxTorque( float value );
	float GetSteeringMotorMaxTorque() const;
	void EnableSteeringLimit( bool value );
	bool IsSteeringLimitEnabled() const;
	void SetSteeringLimit( RnLimit const& value );
	RnLimit GetSteeringLimit() const;
	float GetSteeringAngle() const;
	void EnableSpinMotor( bool value );
	bool IsSpinMotorEnabled() const;
	void SetSpinMotorTargetVelocity( float value );
	float GetSpinMotorTargetVelocity() const;
	void SetSpinMotorMaxTorque( float value );
	float GetSpinMotorMaxTorque() const;
	RnVehicle* GetVehicle() const;
	int GetVehicleWheelIndex() const;
	void SetVehicle( RnVehicle* value, int index );

	void WakeBodies();
	float ComputeMaxFrictionTorque( float value ) const;
	void SetSteeringMotorFriction( float value );
	void SetSpinMotorFriction( float value );

	float suspensionFrequency = 0, suspensionDampingRatio = 0;
	float suspensionRestLoad = 0, suspensionHeightOffset = 0;
	bool suspensionLimitEnabled = false;
	RnLimit suspensionLimit{ -1, 1 };
	RnWheelSteeringMotorMode steeringMotorMode = RnWheelSteeringMotorMode::Disabled;
	float steeringMotorFrequency = 0, steeringMotorDampingRatio = 0;
	float steeringMotorTargetAngle = 0, steeringMotorTargetVelocity = 0, steeringMotorMaxTorque = 0;
	bool steeringLimitEnabled = false;
	RnLimit steeringLimit{ -RnGeometryMath::HalfPi, RnGeometryMath::HalfPi };
	bool spinMotorEnabled = false;
	float spinMotorTargetVelocity = 0, spinMotorMaxTorque = 0;
	RnVehicle* vehicle = nullptr;
	int vehicleWheelIndex = -1;
	float spinLambda, steeringLambda, steeringLower, steeringUpper;
	float suspensionLower, suspensionUpper, tiltLambda, xLambda, yLambda, springLambda;
};
