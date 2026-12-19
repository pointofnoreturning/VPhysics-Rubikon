//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#include "rubikon/vehiclestabilizer.h"
#include "rubikon/body.h"
#include "rubikon/wheeljoint.h"
#include "rubikon/rnmath.inl"
#include "rubikon/vehicle.h"
#include <algorithm>
#include <cfloat>
#include <cmath>
#include <new>

void rnSolveConstraint( RnVehicleStabilizerConstraint::RnAngularMotor& motor, RnVector3& omega )
{
	float delta = -( omega.Dot( motor.axis ) + motor.bias + motor.gamma*motor.lambda ) * motor.mass;
	motor.lambda += delta;
	omega += motor.response * delta;
}

void rnPrepareAngularMotor( RnVehicleStabilizerConstraint::RnAngularMotor& motor, RnBody const* body, RnVector3 const& axis, float error, float frequency, float dampingRatio, float lambda, float dt )
{
	RnVector3 response = body->inverseInertia * axis;
	float inverse = response.Dot( axis );
	if ( inverse <= 0 || inverse*inverse <= RnGeometryMath::ZeroThresholdUpper )
		return;

	float inertia = 1 / inverse;
	float omega = frequency * RnGeometryMath::TwoPi;
	float damping = 2 * dampingRatio * omega * inertia;
	float spring = omega * omega * inertia * dt;
	motor.axis = axis;
	motor.response = response;
	motor.gamma = 1 / ( (damping + spring) * dt );
	motor.bias = spring * motor.gamma * error;
	motor.mass = 1 / (inverse + motor.gamma);
	motor.lambda = lambda;
}

RnVehicleStabilizer::RnVehicleStabilizer()
{
}

RnVehicleStabilizer::~RnVehicleStabilizer()
{
}

float RnVehicleStabilizer::GetTargetRoll() const
{
	return targetRoll;
}

void RnVehicleStabilizer::SetTargetRoll( float value )
{
	float angle = std::fmod( value + RnGeometryMath::Pi, RnGeometryMath::TwoPi );

	if ( angle < 0 )
		angle += RnGeometryMath::TwoPi;

	targetRoll = angle - RnGeometryMath::Pi;
}

float RnVehicleStabilizer::GetRollFrequency() const
{
	return rollFrequency;
}

void RnVehicleStabilizer::SetRollFrequency( float value )
{
	rollFrequency = value;
}

float RnVehicleStabilizer::GetRollDampingRatio() const
{
	return rollDampingRatio;
}

void RnVehicleStabilizer::SetRollDampingRatio( float value )
{
	rollDampingRatio = value;
}

float RnVehicleStabilizer::GetRollLambda() const
{
	return rollLambda;
}

float RnVehicleStabilizer::GetTargetPitch() const
{
	return targetPitch;
}

void RnVehicleStabilizer::SetTargetPitch( float value )
{
	float angle = std::fmod( value + RnGeometryMath::Pi, RnGeometryMath::TwoPi );

	if ( angle < 0 )
		angle += RnGeometryMath::TwoPi;

	targetPitch = angle - RnGeometryMath::Pi;
}

float RnVehicleStabilizer::GetPitchFrequency() const
{
	return pitchFrequency;
}

void RnVehicleStabilizer::SetPitchFrequency( float value )
{
	pitchFrequency = value;
}

float RnVehicleStabilizer::GetPitchDampingRatio() const
{
	return pitchDampingRatio;
}

void RnVehicleStabilizer::SetPitchDampingRatio( float value )
{
	pitchDampingRatio = value;
}

float RnVehicleStabilizer::GetPitchLambda() const
{
	return pitchLambda;
}

float RnVehicleStabilizer::GetLinearLambda() const
{
	return linearLambda;
}

float RnVehicleStabilizer::GetStrengthScale() const
{
	return strengthScale;
}

void RnVehicleStabilizer::SetFadeOutStartAngle( float value )
{
	fadeStartCos = std::cos( std::clamp( value, 0.0f, RnGeometryMath::Radians( 89 ) ) );
}

void RnVehicleStabilizer::SetFadeOutEndAngle( float value )
{
	fadeEndCos = std::cos( std::clamp( value, 0.0f, RnGeometryMath::Radians( 89 ) ) );
}

void RnVehicleStabilizer::OnPreSolve( RnVehicleBodies const& bodies, RnVehicleTires const& tires )
{
	grounded = false;

	for ( int i = 0; i < bodies.GetWheelCount(); ++i )
		if ( tires.IsWheelInContact(i) )
		{
			grounded = true;
			break;
		}
}

void RnVehicleStabilizer::LoadVelocityConstraints( RnVehicleBodies const& bodies, RnVehicleStabilizerConstraint* constraint, int index, RnVector3* velocities, float dt )
{
	RnVehicleStabilizerConstraint& c = *new (constraint) RnVehicleStabilizerConstraint{};
	c.index = index;
	const RnBody* body = bodies.chassis;

	if ( body->inverseMass == 0 )
	{
		linearLambda = rollLambda = pitchLambda = 0;
		return;
	}

	RnVector3& velocity = velocities[2*index];
	RnVector3& omega = velocities[2*index+1];
	RnVector3 up = bodies.GetChassisUp();
	strengthScale = fadeStartCos > fadeEndCos
		? std::clamp( (up.z-fadeEndCos)/(fadeStartCos-fadeEndCos), 0.0f, 1.0f )
		: float(up.z >= fadeStartCos);

	auto error = []( float angle )
	{
		float x = std::fmod( angle + RnGeometryMath::Pi, RnGeometryMath::TwoPi );
		return (x < 0 ? x + RnGeometryMath::TwoPi : x) - RnGeometryMath::Pi;
	};

	if ( pitchFrequency*strengthScale >= 0.1f )
		rnPrepareAngularMotor( c.pitch, body, bodies.GetChassisLeft(), error(bodies.GetChassisPitch()-targetPitch),
			pitchFrequency*strengthScale, pitchDampingRatio, pitchLambda, dt );
	else
		pitchLambda = 0;

	if ( rollFrequency*strengthScale >= 0.1f )
		rnPrepareAngularMotor( c.roll, body, bodies.GetChassisForward(), error(bodies.GetChassisRoll()-targetRoll),
			rollFrequency*strengthScale, rollDampingRatio, rollLambda, dt );
	else
		rollLambda = linearLambda = 0;

	if ( grounded && rollFrequency*strengthScale >= 0.1f )
	{
		RnVector3 center{};

		for ( const RnVehicleBodies::Wheel& w : bodies.wheels )
			center += (w.body->transform.position - up * w.radius);

		center *= (1.0f/bodies.GetWheelCount());
		c.arm = up * (center - body->worldMassCenter).Dot( up );
		c.axis = bodies.GetChassisLeft();
		c.inverseMass = body->inverseMass;
		RnVector3 angular = c.arm.Cross( c.axis );
		c.response = body->inverseInertia * angular;
		float inverse = c.inverseMass + angular.Dot( c.response );
		c.mass = inverse*inverse > RnGeometryMath::ZeroThresholdUpper ? 1/inverse : 0;
		c.lambda = linearLambda;
		c.targetSpeed = (velocity + omega.Cross( c.arm )).Dot( c.axis );
	}
	else
	{
		linearLambda = 0;
	}

	omega += c.roll.response * c.roll.lambda;
	omega += c.pitch.response * c.pitch.lambda;
	omega += c.response * c.lambda;
	velocity += c.axis * (c.inverseMass*c.lambda);
}

void RnVehicleStabilizer::SolveVelocityConstraints( RnVehicleStabilizerConstraint* constraint, RnVector3* velocities )
{
	RnVehicleStabilizerConstraint& c = *constraint;
	RnVector3& velocity = velocities[2*c.index];
	RnVector3& omega = velocities[2*c.index+1];
	rnSolveConstraint( c.pitch, omega );

	float rollSpeed = (c.roll.response * c.roll.lambda).Cross( c.arm ).Dot( c.axis );
	RnVector3 linear = velocity - c.axis * (c.inverseMass*c.lambda);
	RnVector3 angular = omega - c.response * c.lambda;
	float speed = (linear + angular.Cross( c.arm )).Dot( c.axis ) - c.targetSpeed;
	float correction = 0;

	if ( rollSpeed*speed > 0 )
		correction = rollSpeed > 0 ? std::min(rollSpeed,speed) : std::max(rollSpeed,speed);

	float lambda = -correction*c.mass;
	float delta = lambda - c.lambda;
	c.lambda = lambda;
	velocity += c.axis * (c.inverseMass*delta);
	omega += c.response * delta;
	rnSolveConstraint( c.roll, omega );
}

void RnVehicleStabilizer::SaveVelocityConstraints( RnVehicleStabilizerConstraint const* constraint )
{
	pitchLambda = constraint->pitch.lambda;
	rollLambda = constraint->roll.lambda;
	linearLambda = constraint->lambda;
}
