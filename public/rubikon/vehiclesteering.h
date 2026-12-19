//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#pragma once
#include "graphedge.h"
#include "array.h"

class RnBody;
struct RnQuaternion;
struct RnSteeringAngularConstraint1
{
	int indices[3], wheel;
	RnVector3 axes[3];
	float mass, lambda;
	RnVector3 response[3];
};
struct RnVector3;
class RnVehicleBodies;
class RnVehicleDesc;

class RnVehicleSteering
{
public:
	RnVehicleSteering( RnVehicleDesc const& config, RnVehicleBodies const& bodies );

	struct Axle
	{
		RnArray<int> indices;
		float offset;
		bool steered, constrained;
	};
	struct Wheel
	{
		class RnWheelJoint* joint;
		float lateral, forward, lambda;
		bool steered;
	};

	float GetSteeringInput() const;
	void SetSteeringAngle( float requestedAngle );
	void SetSteeringInput( float value );
	float GetMaxSteeringAngle() const;
	void SetSteeringMotorEnabled( bool enabled );
	bool IsWheelSteered( int i ) const;
	float GetWheelAngle( int i, RnVehicleBodies const& bodies ) const;
	int GetSteeringConstraintCount() const;
	void ClearSteeringConstraintLambdas();
	void LoadVelocityConstraints( RnVehicleBodies const& vehicleBodies, RnSteeringAngularConstraint1* constraints, int constraintCount, int chassisIndex, int const* indices, RnVector3* velocities );

	void SolveVelocityConstraints( RnSteeringAngularConstraint1* constraints, int count, RnVector3* velocities );
	void SaveVelocityConstraints( RnSteeringAngularConstraint1 const* constraints, int count );
	void ProjectPositionConstraints( RnVehicleBodies const& vehicleBodies );

	RnArray<Axle> axles;
	RnArray<Wheel> wheels;
	float input = 0, maxAngle = 0, motorFriction = 0;
};

float CalcAckermannGradient( float angle, float lateral, float offset );
void ApplyOrientationOmega( RnBody* body, RnVector3 const& rotation );
float CalcWheelAngle( RnQuaternion const& basis, RnVector3 const& left );
