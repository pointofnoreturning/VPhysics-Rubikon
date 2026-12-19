//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#pragma once
#include "graphedge.h"

class RnBody;
struct RnVector3;
class RnVehicleBodies;
class RnVehicleTires;

struct RnVehicleStabilizerConstraint
{
	struct RnAngularMotor
	{
		RnVector3 axis;
		float bias, gamma, mass, lambda;
		RnVector3 response;
	};
	int index;
	RnAngularMotor pitch, roll;
	RnVector3 arm, axis;
	float mass, lambda, targetSpeed, inverseMass;
	RnVector3 response;
	unsigned char padding088[8];
};

class RnVehicleStabilizer
{
public:
	RnVehicleStabilizer();
	~RnVehicleStabilizer();

	float GetTargetRoll() const;
	void SetTargetRoll( float value );
	float GetRollFrequency() const;
	void SetRollFrequency( float value );
	float GetRollDampingRatio() const;
	void SetRollDampingRatio( float value );
	float GetRollLambda() const;
	float GetTargetPitch() const;
	void SetTargetPitch( float value );
	float GetPitchFrequency() const;
	void SetPitchFrequency( float value );
	float GetPitchDampingRatio() const;
	void SetPitchDampingRatio( float value );
	float GetPitchLambda() const;
	float GetLinearLambda() const;
	float GetStrengthScale() const;
	void SetFadeOutStartAngle( float value );
	void SetFadeOutEndAngle( float value );
	void OnPreSolve( RnVehicleBodies const& bodies, RnVehicleTires const& tires );
	void LoadVelocityConstraints( RnVehicleBodies const& bodies, RnVehicleStabilizerConstraint* constraint, int index, RnVector3* velocities, float dt );

	void SolveVelocityConstraints( RnVehicleStabilizerConstraint* constraint, RnVector3* velocities );
	void SaveVelocityConstraints( RnVehicleStabilizerConstraint const* constraint );

	float targetRoll = 0, rollFrequency = 1, rollDampingRatio = 1.5f;
	float targetPitch = 0, pitchFrequency = 0.5f, pitchDampingRatio = 1.5f;
	float rollLambda = 0, pitchLambda = 0, linearLambda = 0;
	// Cosines of 60 and 85 degrees.
	float fadeStartCos = 0.49999997f, fadeEndCos = 0.087155804f, strengthScale = 1;
	bool grounded = false;
};

void rnSolveConstraint( RnVehicleStabilizerConstraint::RnAngularMotor& motor, RnVector3& omega );
void rnPrepareAngularMotor( RnVehicleStabilizerConstraint::RnAngularMotor& motor, RnBody const* body, RnVector3 const& axis, float error, float frequency, float dampingRatio, float lambda, float dt );
