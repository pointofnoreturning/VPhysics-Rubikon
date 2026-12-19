//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#include "rubikon/wheeljoint.h"
#include "constraintsizes.h"
#include "rubikon/body.h"
#include "jointsolver.inl"
#include "rubikon/world.h"
#include <cfloat>
#include <cstring>

using RnJointSolver::SolveAngular;
using RnJointSolver::SolveLinear;
using Mode = RnWheelSteeringMotorMode;

RnWheelJoint::RnWheelJoint( RnWorld* owner, RnBody* a, const RnTransform& frameA,
                            RnBody* b, const RnTransform& frameB, bool collide )
    : RnJoint( owner, RnJointType::Wheel, a, frameA, b, frameB, collide )
{
	Reset();
}

RnWheelJoint::~RnWheelJoint() = default;

void RnWheelJoint::Reset()
{
	spinLambda = steeringLambda = steeringLower = steeringUpper = 0;
	suspensionLower = suspensionUpper = tiltLambda = xLambda = yLambda = springLambda = 0;
}

void RnWheelJoint::ResetLambdas()
{
	Reset();
}

float RnWheelJoint::GetConstraintForce( float dt ) const
{
	return RnVector3{ xLambda, yLambda, springLambda + suspensionLower + suspensionUpper }.Length() / dt;
}

float RnWheelJoint::GetConstraintTorque( float dt ) const
{
	return RnVector3{ tiltLambda, steeringLower + steeringUpper, 0 }.Length() / dt;
}

static bool SuspensionChanged( float oldValue, float value )
{
	float scale = std::max( { 1.f, std::abs( value ), std::abs( oldValue ) } );
	return std::abs( value - oldValue ) >= FLT_EPSILON * scale;
}

void RnWheelJoint::SetSuspensionFrequency( float value )
{
	if ( !SuspensionChanged( suspensionFrequency, value ) )
		return;

	suspensionFrequency = value;
	WakeBodies();
}

float RnWheelJoint::GetSuspensionFrequency() const
{
	return suspensionFrequency;
}

void RnWheelJoint::SetSuspensionDampingRatio( float value )
{
	if ( !SuspensionChanged( suspensionDampingRatio, value ) )
		return;

	suspensionDampingRatio = value;
	WakeBodies();
}

float RnWheelJoint::GetSuspensionDampingRatio() const
{
	return suspensionDampingRatio;
}

void RnWheelJoint::SetSuspensionRestLoad( float value )
{
	if ( !SuspensionChanged( suspensionRestLoad, value ) )
		return;

	suspensionRestLoad = value;
	WakeBodies();
}

float RnWheelJoint::GetSuspensionRestLoad() const
{
	return suspensionRestLoad;
}

void RnWheelJoint::SetSuspensionHeightOffset( float value )
{
	if ( !SuspensionChanged( suspensionHeightOffset, value ) )
		return;

	suspensionHeightOffset = value;
	WakeBodies();
}

float RnWheelJoint::GetSuspensionHeightOffset() const
{
	return suspensionHeightOffset;
}

void RnWheelJoint::EnableSuspensionLimit( bool value )
{
	if ( suspensionLimitEnabled == value )
		return;

	WakeBodies();
	suspensionLower = suspensionUpper = 0;
	suspensionLimitEnabled = value;
}

bool RnWheelJoint::IsSuspensionLimitEnabled() const
{
	return suspensionLimitEnabled;
}

void RnWheelJoint::SetSuspensionLimit( RnLimit const& value )
{
	if ( suspensionLimit.lower == value.lower && suspensionLimit.upper == value.upper )
		return;

	WakeBodies();
	suspensionLower = suspensionUpper = 0;
	suspensionLimit = value;
}

RnLimit RnWheelJoint::GetSuspensionLimit() const
{
	return suspensionLimit;
}

void RnWheelJoint::SetSteeringMotorMode( RnWheelSteeringMotorMode value )
{
	if ( steeringMotorMode == value )
		return;

	WakeBodies();
	steeringLambda = 0;
	steeringMotorMode = value;
}

RnWheelSteeringMotorMode RnWheelJoint::GetSteeringMotorMode() const
{
	return steeringMotorMode;
}

void RnWheelJoint::SetSteeringMotorFrequency( float value )
{
	if ( steeringMotorFrequency == value )
		return;

	WakeBodies();

	if ( steeringMotorMode == Mode::Position && value <= 0 )
		steeringLambda = 0;

	steeringMotorFrequency = value;
}

float RnWheelJoint::GetSteeringMotorFrequency() const
{
	return steeringMotorFrequency;
}

void RnWheelJoint::SetSteeringMotorDampingRatio( float value )
{
	if ( steeringMotorDampingRatio == value )
		return;

	WakeBodies();
	steeringMotorDampingRatio = value;
}

float RnWheelJoint::GetSteeringMotorDampingRatio() const
{
	return steeringMotorDampingRatio;
}

void RnWheelJoint::SetSteeringMotorTargetAngle( float value )
{
	if ( steeringMotorTargetAngle == value )
		return;

	WakeBodies();
	steeringMotorTargetAngle = value;
}

float RnWheelJoint::GetSteeringMotorTargetAngle() const
{
	return steeringMotorTargetAngle;
}

void RnWheelJoint::SetSteeringMotorTargetVelocity( float value )
{
	if ( steeringMotorTargetVelocity == value )
		return;

	if ( steeringMotorMode == Mode::Velocity )
	{
		WakeBodies();
	}

	steeringMotorTargetVelocity = value;
}

float RnWheelJoint::GetSteeringMotorTargetVelocity() const
{
	return steeringMotorTargetVelocity;
}

void RnWheelJoint::SetSteeringMotorMaxTorque( float value )
{
	value = std::max( 0.f, value );

	if ( steeringMotorMaxTorque == value )
		return;

	if ( steeringMotorMode == Mode::Velocity )
	{
		WakeBodies();

		if ( value <= 0 )
			steeringLambda = 0;
	}

	steeringMotorMaxTorque = value;
}

float RnWheelJoint::GetSteeringMotorMaxTorque() const
{
	return steeringMotorMaxTorque;
}

void RnWheelJoint::EnableSteeringLimit( bool value )
{
	if ( steeringLimitEnabled == value )
		return;

	WakeBodies();
	steeringLower = steeringUpper = 0;
	steeringLimitEnabled = value;
}

bool RnWheelJoint::IsSteeringLimitEnabled() const
{
	return steeringLimitEnabled;
}

void RnWheelJoint::SetSteeringLimit( RnLimit const& value )
{
	if ( steeringLimit.lower == value.lower && steeringLimit.upper == value.upper )
		return;

	WakeBodies();
	steeringLower = steeringUpper = 0;
	steeringLimit = value;
}

RnLimit RnWheelJoint::GetSteeringLimit() const
{
	return steeringLimit;
}

void RnWheelJoint::EnableSpinMotor( bool value )
{
	if ( spinMotorEnabled == value )
		return;

	WakeBodies();
	spinLambda = 0;
	spinMotorEnabled = value;
}

bool RnWheelJoint::IsSpinMotorEnabled() const
{
	return spinMotorEnabled;
}

void RnWheelJoint::SetSpinMotorTargetVelocity( float value )
{
	if ( spinMotorTargetVelocity == value )
		return;

	WakeBodies();
	spinMotorTargetVelocity = value;
}

float RnWheelJoint::GetSpinMotorTargetVelocity() const
{
	return spinMotorTargetVelocity;
}

void RnWheelJoint::SetSpinMotorMaxTorque( float value )
{
	value = std::max( 0.f, value );

	if ( spinMotorMaxTorque == value )
		return;

	WakeBodies();
	spinMotorMaxTorque = value;
}

float RnWheelJoint::GetSpinMotorMaxTorque() const
{
	return spinMotorMaxTorque;
}

RnVehicle* RnWheelJoint::GetVehicle() const
{
	return vehicle;
}

int RnWheelJoint::GetVehicleWheelIndex() const
{
	return vehicleWheelIndex;
}

void RnWheelJoint::SetVehicle( RnVehicle* value, int index )
{
	vehicle = value;
	vehicleWheelIndex = index;
}

void RnWheelJoint::WakeBodies()
{
	bodies[0]->WakeUp();
	bodies[1]->WakeUp();
}

void RnWheelJoint::SetSteeringMotorFriction( float value )
{
	if ( value <= 0 )
	{
		SetSteeringMotorMode( Mode::Disabled );
		return;
	}

	float torque = ComputeMaxFrictionTorque( value );
	SetSteeringMotorMode( Mode::Velocity );
	SetSteeringMotorTargetVelocity( 0 );
	SetSteeringMotorMaxTorque( torque );
}

void RnWheelJoint::SetSpinMotorFriction( float value )
{
	if ( value <= 0 )
	{
		EnableSpinMotor( false );
		return;
	}

	float torque = ComputeMaxFrictionTorque( value );
	EnableSpinMotor( true );
	SetSpinMotorTargetVelocity( 0 );
	SetSpinMotorMaxTorque( torque );
}

float RnWheelJoint::ComputeMaxFrictionTorque( float friction ) const
{
	int i = bodies[1]->type == RnBodyType::Dynamic ? 1 : 0;

	if ( bodies[i]->type != RnBodyType::Dynamic )
		return 0;

	float inv = bodies[i]->inverseMass;
	float mass = inv > 0 ? 1 / inv : 0;
	float radius = RnJointSolver::FrictionRadius( bodies[i]->localInertia, inv );
	float arm = (bodies[i]->localMassCenter - frames[i].position).Length();
	return world->gravity.Length() * mass * friction * std::max( radius, arm );
}

struct WheelAngularLimit
{
	RnVector3 axis;
	float bias, mass, lambda, lower, upper;
	RnVector3 angularA, angularB;
};

struct WheelConstraints
{
	int indexA, indexB;
	RnSoftAngularConstraint1 spin, steering;
	WheelAngularLimit steerLo, steerHi;
	RnLinearLimitConstraint travelLo, travelHi;
	RnAngularConstraint1 tilt;
	RnLinearConstraint1 x, y;
	RnSoftLinearConstraint1 spring;
	unsigned char padding[12];
};

struct Axes
{
	explicit Axes( const RnJoint& j )
	{
		RnQuaternion q = j.GetBasis1();
		x = q.Rotate( {1,0,0} );
		y = q.Rotate( {0,1,0} );
		z = q.Rotate( {0,0,1} );
		spin = j.GetBasis2().Rotate( {0,1,0} );
		tilt = spin.Cross( z );
		sx = spin.Dot( x );
		sy = spin.Dot( y );
	}

	float Angle() const
	{
		return -std::atan2( sx, sy );
	}

	// Derivative of the projected axle heading.
	bool ComputeSteeringAxis( RnVector3& axis ) const
	{
		float d = sx*sx + sy*sy;

		if ( d < 0.0001f )
		{
			axis = {};
			return false;
		}

		axis = (x * sy - y * sx).Cross( spin ) / d;
		return true;
	}

	RnVector3 x, y, z, spin, tilt;
	float sx, sy;
};

struct WheelAnchors
{
	explicit WheelAnchors( const RnJoint& j )
	{
		RnVector3 point = j.GetOrigin2();
		delta = point - j.GetOrigin1();
		rA = point - j.bodies[0]->worldMassCenter;
		rB = point - j.bodies[1]->worldMassCenter;
	}

	RnVector3 delta, rA, rB;
};

static RnLimit Gaps( float angle, RnLimit limit )
{
	float center = ( limit.lower + limit.upper ) * 0.5f;
	angle -= center;

	if ( angle < -RnGeometryMath::Pi )
		angle += RnGeometryMath::TwoPi;
	else if ( angle > RnGeometryMath::Pi )
		angle -= RnGeometryMath::TwoPi;

	return { angle - ( limit.lower - center ), angle - ( limit.upper - center ) };
}

struct Spring
{
	Spring( float mass, float frequency, float damping, float error, float load, float dt )
	{
		float omega = frequency * RnGeometryMath::TwoPi;
		float stiffness = omega*omega*mass*dt;
		gamma = 1 / ( ( 2*damping*omega*mass + stiffness ) * dt );
		bias = stiffness*gamma*error + load*gamma*dt;
	}

	float bias, gamma;
};

int gWheelJointConstraintSize = rnConstraintStride<WheelConstraints>();

float RnWheelJoint::GetSuspensionOffset() const
{
	return (GetOrigin2() - GetOrigin1()).Dot( GetBasis1().Rotate( {0,0,1} ) );
}

float RnWheelJoint::GetSteeringAngle() const
{
	return Axes( *this ).Angle();
}

int RnWheelJoint::LoadVelocityConstraints( unsigned char* buffer, RnVector3* velocities, int ia, int ib, float dt )
{
	WheelConstraints c{};
	c.indexA = ia;
	c.indexB = ib;
	const RnBody* a = bodies[0];
	const RnBody* b = bodies[1];
	const Axes q( *this );
	const WheelAnchors p( *this );
	RnVector3 axis;

	if ( spinMotorEnabled )
		rnCreateConstraint( c.spin, a, b, q.spin, -spinMotorTargetVelocity, 0, spinLambda, dt*spinMotorMaxTorque );

	if ( q.ComputeSteeringAxis( axis ) )
	{
		RnAngularConstraint1 row;
		rnCreateConstraint( row, a, b, axis, 0 );

		if ( steeringMotorMode == Mode::Position && steeringMotorFrequency > 0 && row.mass > 0 )
		{
			Spring s( row.mass, steeringMotorFrequency, steeringMotorDampingRatio, q.Angle() - steeringMotorTargetAngle, 0, dt );

			rnCreateConstraint( c.steering, a, b, axis, s.bias, s.gamma, steeringLambda, FLT_MAX );
		}
		else if ( steeringMotorMode == Mode::Velocity && steeringMotorMaxTorque > 0 )
		{
			rnCreateConstraint( c.steering, a, b, axis, -steeringMotorTargetVelocity, 0, steeringLambda, dt*steeringMotorMaxTorque );
		}

		if ( steeringLimitEnabled )
		{
			RnLimit g = Gaps( q.Angle(), steeringLimit );
			c.steerLo = { axis, std::max( g.lower, 0.f )/dt, row.mass, steeringLower, 0, FLT_MAX, row.angularA, row.angularB };

			c.steerHi = { axis, std::min( g.upper, 0.f )/dt, row.mass, steeringUpper, -FLT_MAX, 0, row.angularA, row.angularB };
		}
	}

	float travel = p.delta.Dot( q.z );

	if ( suspensionLimitEnabled )
	{
		rnCreateConstraint( c.travelLo, a, p.rA, b, p.rB, std::max( travel - suspensionLimit.lower, 0.f )/dt, q.z, suspensionLower, 0, FLT_MAX );

		rnCreateConstraint( c.travelHi, a, p.rA, b, p.rB, std::min( travel - suspensionLimit.upper, 0.f )/dt, q.z, suspensionUpper, -FLT_MAX, 0 );
	}

	rnCreateConstraint( c.tilt, a, b, q.tilt, tiltLambda );
	rnCreateConstraint( c.x, a, p.rA, b, p.rB, q.x, xLambda );
	rnCreateConstraint( c.y, a, p.rA, b, p.rB, q.y, yLambda );
	rnCreateConstraint( c.spring, a, p.rA, b, p.rB, q.z, 0, 0, springLambda, FLT_MAX );

	if ( suspensionFrequency > 0 && suspensionDampingRatio > 0 && c.spring.mass > 0 )
	{
		Spring s( c.spring.mass, suspensionFrequency, suspensionDampingRatio, travel + suspensionHeightOffset, suspensionRestLoad, dt );

		rnCreateConstraint( c.spring, a, p.rA, b, p.rB, q.z, s.bias, s.gamma, springLambda, FLT_MAX );
	}

	RnVector3 torque = q.spin * spinLambda + axis * (steeringLambda + steeringLower + steeringUpper) + q.tilt * tiltLambda;

	RnVector3 impulse = q.x * xLambda + q.y * yLambda + q.z * (springLambda + suspensionLower + suspensionUpper);

	RnVector3* va = velocities + 2*ia;
	RnVector3* vb = velocities + 2*ib;
	va[0] = va[0] - impulse * a->inverseMass;
	vb[0] = vb[0] + impulse * b->inverseMass;
	va[1] = va[1] - a->inverseInertia * (torque + p.rA.Cross( impulse ));
	vb[1] = vb[1] + b->inverseInertia * (torque + p.rB.Cross( impulse ));
	std::memcpy( buffer, &c, sizeof c );
	return gWheelJointConstraintSize;
}

int RnWheelJoint::SolveVelocityConstraints( unsigned char* buffer, RnVector3* velocities )
{
	WheelConstraints c;
	std::memcpy( &c, buffer, sizeof c );

	RnVector3* a = velocities + 2*c.indexA;
	RnVector3* b = velocities + 2*c.indexB;

	for ( RnSoftAngularConstraint1* m : { &c.spin, &c.steering } )
		SolveAngular( *m, a, b, m->bias, -m->maxLambda, m->maxLambda, m->gamma*m->lambda );

	for ( WheelAngularLimit* row : { &c.steerLo, &c.steerHi } )
		SolveAngular( *row, a, b, row->bias, row->lower, row->upper );

	rnSolveConstraint( c.travelLo, a[0], a[1], b[0], b[1] );
	rnSolveConstraint( c.travelHi, a[0], a[1], b[0], b[1] );
	
	float tilt = -c.tilt.mass * c.tilt.axis.Dot( b[1] - a[1] );
	c.tilt.lambda += tilt;
	a[1] -= c.tilt.angularA * tilt;
	b[1] += c.tilt.angularB * tilt;
	
	SolveLinear( c.x, a, b );
	SolveLinear( c.y, a, b );
	
	rnSolveConstraint( c.spring, a[0], a[1], b[0], b[1] );
	
	std::memcpy( buffer, &c, sizeof c );
	return gWheelJointConstraintSize;
}

int RnWheelJoint::SaveVelocityConstraints( unsigned char* buffer )
{
	WheelConstraints c;
	std::memcpy( &c, buffer, sizeof c );
	spinLambda = c.spin.lambda;
	steeringLambda = c.steering.lambda;
	steeringLower = c.steerLo.lambda;
	steeringUpper = c.steerHi.lambda;
	suspensionLower = c.travelLo.lambda;
	suspensionUpper = c.travelHi.lambda;
	tiltLambda = c.tilt.lambda;
	xLambda = c.x.lambda;
	yLambda = c.y.lambda;
	springLambda = c.spring.lambda;
	return gWheelJointConstraintSize;
}

bool RnWheelJoint::ProjectPositionConstraints()
{
	auto angular = [&]( RnVector3 axis, float error )
	{
		RnMat3 sum = RnJointSolver::CombinedInertia( bodies[0]->inverseInertia, bodies[1]->inverseInertia );
		float inverseMass = axis.Dot( sum * axis );
		if ( inverseMass * inverseMass <= RnGeometryMath::ZeroThreshold )
			return;

		RnVector3 push = axis * (-error / inverseMass);
		bodies[0]->ApplyAngularPush( -push );
		bodies[1]->ApplyAngularPush( push );
	};
	auto linear = [&]( const WheelAnchors& p, RnVector3 axis, float error )
	{
		RnLinearConstraint1 row;
		rnCreateConstraint( row, bodies[0], p.rA, bodies[1], p.rB, axis, 0 );

		RnVector3 push = axis * (-std::clamp( error, -8.f, 8.f )*row.mass);
		bodies[0]->ApplyLinearPushAt( -push, p.rA );
		bodies[1]->ApplyLinearPushAt( push, p.rB );
	};

	if ( steeringLimitEnabled )
	{
		const Axes q( *this );
		RnVector3 axis;

		if ( q.ComputeSteeringAxis( axis ) )
		{
			RnLimit g = Gaps( q.Angle(), steeringLimit );
			constexpr float slop = RnGeometryMath::Radians( 2 ), cap = RnGeometryMath::Radians( 8 );

			if ( g.lower < -slop )
				angular( axis, std::max( g.lower + slop, -cap ) );
			else if ( g.upper > slop )
				angular( axis, std::min( g.upper - slop, cap ) );
		}
	}

	if ( suspensionLimitEnabled )
	{
		const WheelAnchors p( *this );
		RnVector3 z = GetBasis1().Rotate( {0,0,1} );
		float t = p.delta.Dot( z );

		if ( t < suspensionLimit.lower )
			linear( p, z, t - suspensionLimit.lower );
		else if ( t > suspensionLimit.upper )
			linear( p, z, t - suspensionLimit.upper );
	}

	const Axes q( *this );
	angular( q.tilt, q.spin.Dot( q.z ) );

	int count = suspensionFrequency != 0 && suspensionDampingRatio != 0 ? 2 : 3;

	for ( int i = 0; i < count; ++i )
	{
		const WheelAnchors p( *this );
		RnVector3 axis = GetBasis1().Rotate( { float(i == 0), float(i == 1), float(i == 2) } );
		linear( p, axis, p.delta.Dot( axis ) );
	}

	return true;
}
