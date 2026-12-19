//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#include "rubikon/vehiclesteering.h"
#include "rubikon/body.h"
#include "rubikon/wheeljoint.h"
#include "rubikon/rnmath.inl"
#include "rubikon/vehicle.h"
#include <algorithm>
#include <cfloat>
#include <cmath>
#include <new>

static float WheelAngle( float angle, float lateral, float offset )
{
	if ( std::abs(offset) < 0.1f )
		return angle;

	float t = std::tan(angle);
	return std::atan( t / std::max(0.001f,1-lateral*t/offset) );
}

float CalcAckermannGradient( float angle, float lateral, float offset )
{
	if ( std::abs(offset) < 0.1f )
		return 1;

	float ratio = lateral / offset;
	return -2 / (2*ratio*std::sin(2*angle) + ratio*ratio*(std::cos(2*angle)-1) - 2);
}

void ApplyOrientationOmega( RnBody* body, RnVector3 const& rotation )
{
	const float (&m)[9] = body->inverseInertia.elements;
	RnVector3 a{m[0],m[1],m[2]}, b{m[3],m[4],m[5]}, c{m[6],m[7],m[8]};
	float det = a.Dot( b.Cross( c ) );
	RnVector3 impulse{ b.Cross( c ).Dot( rotation ), c.Cross( a ).Dot( rotation ), a.Cross( b ).Dot( rotation ) };
	body->ApplyAngularPush( det*det > RnGeometryMath::ZeroThresholdUpper
		? impulse * (1/det)
		: RnVector3{} );
}

float CalcWheelAngle( RnQuaternion const& basis, RnVector3 const& left )
{
	return -std::atan2( left.Dot( basis.Rotate( {1,0,0} ) ), left.Dot( basis.Rotate( {0,1,0} ) ) );
}

RnVehicleSteering::RnVehicleSteering( RnVehicleDesc const& config, RnVehicleBodies const& bodies )
{
	maxAngle = config.maxSteeringAngle;
	motorFriction = std::max( 0.0f, config.steeringFriction );

	for ( const RnVehicleDesc::Wheel& w : config.wheels )
	{
		RnWheelJoint* j = w.joint;
		RnVector3 anchor = j->bodies[0] == config.chassis ? j->GetOrigin1() : j->GetOrigin2();
		RnVector3 delta = anchor - config.chassis->transform.position;
		wheels.PushBack( { j, delta.Dot( bodies.GetChassisLeft() ), delta.Dot( bodies.GetChassisForward() ), 0, false } );
	}

	float pivot = 0;
	int count = 0;

	for ( const RnVehicleDesc::Axle& a : config.axles )
		if ( !a.steered )
			for ( int i : a.indices )
			{
				pivot += wheels[i].forward;
				++count;
			}

	pivot /= std::max( 1, count );

	for ( const RnVehicleDesc::Axle& a : config.axles )
	{
		axles.PushBack( { a.indices, 0, a.steered, false } );

		for ( int i : a.indices )
		{
			wheels[i].steered = a.steered;
			axles.back().offset += (wheels[i].forward - pivot) / a.indices.size();
		}

		for ( int i : a.indices )
		{
			const RnVehicleSteering::Wheel& wheel = wheels[i];
			RnLimit limit{};

			if ( a.steered )
			{
				limit.lower = WheelAngle( -maxAngle, wheel.lateral, axles.back().offset );
				limit.upper = WheelAngle( maxAngle, wheel.lateral, axles.back().offset );
				wheel.joint->SetSteeringMotorFrequency( 20 );
				wheel.joint->SetSteeringMotorDampingRatio( 1 );
				wheel.joint->SetSteeringMotorMode( RnWheelSteeringMotorMode::Position );
			}

			wheel.joint->SetSteeringLimit( limit );
			wheel.joint->EnableSteeringLimit( true );
		}
	}
}

float RnVehicleSteering::GetSteeringInput() const
{
	return input;
}

void RnVehicleSteering::SetSteeringAngle( float requestedAngle )
{
	float lo = FLT_MAX, hi = -FLT_MAX;

	for ( const RnVehicleSteering::Axle& a : axles )
		if ( a.steered )
		{
			lo = std::min( lo, a.offset );
			hi = std::max( hi, a.offset );
		}

	float reference = hi < 0.1f ? lo : hi;

	for ( const RnVehicleSteering::Axle& a : axles )
	{
		if ( !a.steered )
			continue;

		float angle = std::abs(reference) < 0.1f
			? requestedAngle
			: std::atan( std::tan(requestedAngle)*a.offset/reference );

		for ( int i : a.indices )
		{
			RnVehicleSteering::Wheel& w = wheels[i];
			float target = WheelAngle( angle, w.lateral, a.offset );

			if ( w.joint->IsSteeringLimitEnabled() )
			{
				RnLimit limit = w.joint->GetSteeringLimit();
				target = std::clamp( target, limit.lower, limit.upper );
			}

			w.joint->SetSteeringMotorTargetAngle( target );
		}
	}
}

void RnVehicleSteering::SetSteeringInput( float value )
{
	input = std::clamp( value, -1.0f, 1.0f );
	SetSteeringAngle( input * maxAngle );
}

float RnVehicleSteering::GetMaxSteeringAngle() const
{
	return maxAngle;
}

void RnVehicleSteering::SetSteeringMotorEnabled( bool enabled )
{
	for ( RnVehicleSteering::Axle& a : axles )
	{
		if ( !a.steered )
			continue;

		a.constrained = !enabled;

		for ( int i : a.indices )
		{
			RnVehicleSteering::Wheel& w = wheels[i];

			if ( !enabled && motorFriction > 0 )
			{
				w.joint->SetSteeringMotorFriction( motorFriction );
			}
			else if ( enabled || w.joint->GetSteeringMotorMode() != RnWheelSteeringMotorMode::Disabled )
			{
				w.joint->SetSteeringMotorMode( enabled
					? RnWheelSteeringMotorMode::Position
					: RnWheelSteeringMotorMode::Disabled );

				w.lambda = 0;
			}
		}
	}
}

bool RnVehicleSteering::IsWheelSteered( int i ) const
{
	return wheels[i].steered;
}

float RnVehicleSteering::GetWheelAngle( int i, RnVehicleBodies const& bodies ) const
{
	RnWheelJoint* j = wheels[i].joint;
	RnQuaternion basis = j->bodies[0] == bodies.GetWheelBody(i) ? j->GetBasis2() : j->GetBasis1();
	return CalcWheelAngle( basis, bodies.GetWheelLeft(i) );
}

int RnVehicleSteering::GetSteeringConstraintCount() const
{
	int count = 0;

	for ( const RnVehicleSteering::Axle& a : axles )
		if ( a.constrained )
			count += std::max( 0, int(a.indices.size())-1 );

	return count;
}

void RnVehicleSteering::ClearSteeringConstraintLambdas()
{
	for ( RnVehicleSteering::Wheel& w : wheels )
		w.lambda = 0;
}

void RnVehicleSteering::LoadVelocityConstraints( RnVehicleBodies const& vehicleBodies, RnSteeringAngularConstraint1* constraints, int constraintCount, int chassisIndex, int const* indices, RnVector3* velocities )
{
	int count = 0;

	for ( const RnVehicleSteering::Axle& a : axles )
	{
		if ( !a.constrained || a.indices.size() < 2 )
			continue;

		int first = a.indices.front();
		float angle = WheelAngle( GetWheelAngle(first,vehicleBodies), -wheels[first].lateral, a.offset );
		auto axis = [&]( int i )
		{
			const RnVehicleSteering::Wheel& w = wheels[i];
			RnQuaternion q = w.joint->bodies[0] == vehicleBodies.chassis
				? w.joint->GetBasis1()
				: w.joint->GetBasis2();
			return q.Rotate( {0,0,1} ) * (1 / CalcAckermannGradient(angle,w.lateral,a.offset));
		};

		for ( int j = 1; j < int(a.indices.size()) && count < constraintCount; ++j )
		{
			int i = a.indices[j];
			RnSteeringAngularConstraint1& c = *new (constraints + count++) RnSteeringAngularConstraint1{};
			c.indices[0] = indices[first];
			c.indices[1] = indices[i];
			c.indices[2] = chassisIndex;
			c.wheel = i;
			c.axes[0] = axis(first) * (-1);
			c.axes[1] = axis(i);
			c.axes[2] = (c.axes[0] + c.axes[1]) * (-1);
			c.lambda = wheels[i].lambda;
			const RnBody* bodies[] = { vehicleBodies.GetWheelBody(first), vehicleBodies.GetWheelBody(i), vehicleBodies.chassis };

			float inverse = 0;

			for ( int k = 0; k < 3; ++k )
			{
				c.response[k] = bodies[k]->inverseInertia * c.axes[k];
				inverse += c.response[k].Dot( c.axes[k] );

				RnVector3& omega = velocities[2*c.indices[k]+1];
				omega += c.response[k] * c.lambda;
			}

			c.mass = inverse*inverse > RnGeometryMath::ZeroThresholdUpper ? 1/inverse : 0;
		}
	}
}

void RnVehicleSteering::SolveVelocityConstraints( RnSteeringAngularConstraint1* constraints, int count, RnVector3* velocities )
{
	for ( int i = 0; i < count; ++i )
	{
		RnSteeringAngularConstraint1& c = constraints[i];
		float speed = 0;

		for ( int k = 0; k < 3; ++k )
			speed += c.axes[k].Dot( velocities[2*c.indices[k]+1] );

		float delta = -speed*c.mass;
		c.lambda += delta;

		for ( int k = 0; k < 3; ++k )
		{
			RnVector3& omega = velocities[2*c.indices[k]+1];
			omega += c.response[k] * delta;
		}
	}
}

void RnVehicleSteering::SaveVelocityConstraints( RnSteeringAngularConstraint1 const* constraints, int count )
{
	for ( int i = 0; i < count; ++i )
		wheels[constraints[i].wheel].lambda = constraints[i].lambda;
}

void RnVehicleSteering::ProjectPositionConstraints( RnVehicleBodies const& vehicleBodies )
{
	auto wrap = []( float angle )
	{
		return angle > RnGeometryMath::Pi
			? angle - RnGeometryMath::TwoPi
			: angle < -RnGeometryMath::Pi ? angle + RnGeometryMath::TwoPi
			: angle;
	};

	for ( const RnVehicleSteering::Axle& axle : axles )
	{
		if ( !axle.constrained || axle.indices.size() < 2 )
			continue;

		// Transform between the individual wheel angle and the angle at the axle center.
		auto convert = [&]( int i, float angle, float sign )
		{
			return WheelAngle( angle, -sign*wheels[i].lateral, axle.offset );
		};
		auto axis = [&]( int i )
		{
			const RnWheelJoint* joint = wheels[i].joint;
			return (joint->bodies[0] == vehicleBodies.chassis
				? joint->GetBasis1()
				: joint->GetBasis2()).Rotate( {0,0,1} );
		};
		int first = axle.indices.front();
		RnBody* a = vehicleBodies.GetWheelBody(first);
		RnVector3 zA = axis(first);
		float angleA = GetWheelAngle(first,vehicleBodies), centerA = convert(first,angleA,1);

		for ( int j = 1; j < int(axle.indices.size()); ++j )
		{
			int i = axle.indices[j];
			RnBody* b = vehicleBodies.GetWheelBody(i);
			RnVector3 zB = axis(i);
			float angleB = GetWheelAngle(i,vehicleBodies), centerB = convert(i,angleB,1);
			float invA = zA.Dot( a->inverseInertia * zA );
			float invB = zB.Dot( b->inverseInertia * zB );
			float sum = invA + invB;
			float impulse = sum*sum > RnGeometryMath::ZeroThresholdUpper
				? -0.1f*wrap(centerB-centerA)/sum
				: 0;
			float deltaA = wrap( convert(first,centerA-invA*impulse,-1) - angleA );
			float deltaB = wrap( convert(i,centerB+invB*impulse,-1) - angleB );

			if ( a->type == RnBodyType::Dynamic )
				ApplyOrientationOmega( a, zA * deltaA );

			if ( b->type == RnBodyType::Dynamic )
				ApplyOrientationOmega( b, zB * deltaB );
		}
	}
}
