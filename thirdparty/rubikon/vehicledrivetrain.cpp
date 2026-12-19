//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#include "rubikon/vehicledrivetrain.h"
#include "rubikon/rnmath.inl"
#include "rubikon/body.h"
#include "rubikon/wheeljoint.h"
#include "rubikon/vehicle.h"
#include <algorithm>
#include <cmath>

RnVehicleDrivetrain::RnVehicleDrivetrain( RnVehicleDesc const& config )
{
	for ( const RnVehicleDesc::Wheel& w : config.wheels )
		joints.PushBack( w.joint );

	for ( const RnVehicleDesc::Axle& a : config.axles )
	{
		RnVehicleDrivetrain::Axle& axle = axles.emplace_back();
		axle.indices = a.indices;
		constexpr float squareMetersPerSquareInch = RnGeometryMath::SquareMetresPerSquareInch;
		axle.forwardTorque = a.forwardTorque / squareMetersPerSquareInch;
		axle.reverseTorque = a.reverseTorque / squareMetersPerSquareInch;
		axle.brakeTorque = a.brakeTorque / squareMetersPerSquareInch;
		axle.maxHandbrakeTorque = a.maxHandbrakeTorque / squareMetersPerSquareInch;

		for ( int i : axle.indices )
		{
			joints[i]->EnableSpinMotor( true );
			joints[i]->SetSpinMotorMaxTorque( 0 );
		}
	}

	lowSpeedTorqueScale = config.lowSpeedTorqueScale;
	fullTorqueSpin = config.fullTorqueSpin;
	topSpeed = config.topSpeedKmh / 3.6f / RnGeometryMath::MetresPerInch;
	reverseSpeed = config.reverseSpeedKmh / 3.6f / RnGeometryMath::MetresPerInch;
	tractionBlend = std::clamp( config.driveBlend, 0.0f, 1.0f );
}

RnVehicleDrivetrain::~RnVehicleDrivetrain()
{
}

float RnVehicleDrivetrain::GetDrivetrainLimitedTopSpeed() const
{
	return topSpeed;
}

float RnVehicleDrivetrain::GetDrivetrainLimitedTopSpeedReverse() const
{
	return reverseSpeed;
}

int RnVehicleDrivetrain::GetAxleCount() const
{
	return int(axles.size());
}

float RnVehicleDrivetrain::GetThrottle() const
{
	return throttle;
}

void RnVehicleDrivetrain::SetThrottle( float value )
{
	throttle = std::clamp( value, -1.0f, 1.0f );
}

float RnVehicleDrivetrain::GetBrake() const
{
	return brake;
}

void RnVehicleDrivetrain::SetBrake( float value )
{
	brake = std::clamp( value, 0.0f, 1.0f );
}

float RnVehicleDrivetrain::GetHandbrake() const
{
	return handbrake;
}

void RnVehicleDrivetrain::SetHandbrake( float value )
{
	handbrake = std::clamp( value, 0.0f, 1.0f );
}

void RnVehicleDrivetrain::SetDriveTorqueScale( float value )
{
	torqueScale = value;
}

void RnVehicleDrivetrain::SetDrivetrainLimitedTopSpeedScale( float value )
{
	speedScale = value;
}

void RnVehicleDrivetrain::SetDrivetrainLimitedTopSpeed( float value )
{
	topSpeed = value;
}

void RnVehicleDrivetrain::SetAxleMaxHandbrakeTorque( int axle, float torque )
{
	if ( axle >= 0 && axle < GetAxleCount() )
		axles[axle].maxHandbrakeTorque = torque;
}

void RnVehicleDrivetrain::UpdateTorques( RnVehicleBodies const& bodies, RnVehicleTires const& tires )
{
	for ( const RnVehicleDrivetrain::Axle& a : axles )
	{
		float share = 1.0f / a.indices.size();
		float drive = torqueScale * throttle * (throttle < 0 ? a.reverseTorque : a.forwardTorque);

		for ( int i : a.indices )
		{
			float radius = bodies.GetWheelRadius(i);
			if ( radius <= 0 )
				continue;

			float spin = bodies.GetWheelSpinAngularVelocity(i);
			float torque = drive * share;
			float sign = -std::copysign( 1.0f, std::abs(spin) > 0.1f ? spin : torque );
			float braking = brake*a.brakeTorque*sign*share;
			float parking = handbrake*a.maxHandbrakeTorque*sign*share;

			if ( parking == 0 && fullTorqueSpin > FLT_EPSILON )
			{
				float t = std::min( 1.0f, std::abs(spin)/fullTorqueSpin );
				torque *= (1-t)*lowSpeedTorqueScale + t;
			}

			float target = 0;
			if ( std::abs(torque) > std::abs(braking+parking) )
			{
				target = torque < 0 ? -reverseSpeed : topSpeed*speedScale;
				if ( handbrake == 0 )
				{
					RnVector3 point, normal, ground;
					tires.GetWheelAverageContactProperties( i, bodies, point, normal, ground );

					const RnBody& wheel = *bodies.GetWheelBody(i);
					RnVector3 axle = bodies.GetWheelLeft(i);

					RnVector3 omega = wheel.angularVelocity - axle * spin;
					RnVector3 velocity = wheel.linearVelocity + omega.Cross( point - wheel.worldMassCenter );
					float speed = (velocity - ground).Dot( axle.Cross( normal ).Unit() );
					float peak = tires.GetWheelLongitudinalPeakSlip(i);

					if ( speed > 0 && spin > 0 && torque > 0 && peak < 1 )
					{
						float blend = tires.GetWheelRollingFrictionBlend(i) * tractionBlend *
							std::clamp( tires.GetWheelOtherSurfaceFrictionCoeff(i)/0.8f, 0.0f, 1.0f );

						target = (1-blend)*target + blend*std::min( target, speed/(1-peak) );
					}
				}
			}

			joints[i]->SetSpinMotorTargetVelocity( target/radius );
			joints[i]->SetSpinMotorMaxTorque( std::abs(braking+torque+parking) );
		}
	}
}

void RnVehicleDrivetrain::OnPreSolve( RnVehicleBodies const& bodies, RnVehicleTires const& tires )
{
	UpdateTorques( bodies, tires );
}
