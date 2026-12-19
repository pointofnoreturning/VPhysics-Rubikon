//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#pragma once
#include "array.h"

class RnVehicleBodies;
class RnVehicleDesc;
class RnVehicleTires;

class RnVehicleDrivetrain
{
public:
	RnVehicleDrivetrain( RnVehicleDesc const& config );
	~RnVehicleDrivetrain();

	struct Axle
	{
		RnArray<int> indices;
		float forwardTorque, reverseTorque, brakeTorque, maxHandbrakeTorque;
	};

	float GetDrivetrainLimitedTopSpeed() const;
	float GetDrivetrainLimitedTopSpeedReverse() const;
	int GetAxleCount() const;
	float GetThrottle() const;
	void SetThrottle( float value );
	float GetBrake() const;
	void SetBrake( float value );
	float GetHandbrake() const;
	void SetHandbrake( float value );
	void SetDriveTorqueScale( float value );
	void SetDrivetrainLimitedTopSpeedScale( float value );
	void SetDrivetrainLimitedTopSpeed( float value );
	void SetAxleMaxHandbrakeTorque( int axle, float torque );
	void UpdateTorques( RnVehicleBodies const& bodies, RnVehicleTires const& tires );
	void OnPreSolve( RnVehicleBodies const& bodies, RnVehicleTires const& tires );

	RnArray<Axle> axles;
	RnArray<class RnWheelJoint*> joints;
	float lowSpeedTorqueScale = 0, fullTorqueSpin = 0, topSpeed = 0, reverseSpeed = 0;
	float throttle = 0, brake = 0, handbrake = 0, torqueScale = 1, speedScale = 1, tractionBlend = 0;
};
