//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#include "rubikon/sphericaljoint.h"
#include "constraintsizes.h"
#include "rubikon/body.h"
#include "jointsolver.inl"
#include "rubikon/world.h"
#include <cstring>

using RnSolverMath::RelativeVelocity;
using RnJointSolver::CombinedInertia;
using RnJointSolver::AngularMass;
using RnJointSolver::Anchors;
using RnJointSolver::RelativeRotation;
using RnJointSolver::ProjectAngular;

struct SphericalAngularLimit
{
	RnVector3 axis;
	float bias, mass, lambda, lower, upper;
	RnVector3 angularA, angularB;
};

struct SphericalAngular
{
	RnVector3 bias, gamma;
	RnMat3 mass;
	RnVector3 lambda;
	float maxLambda;
	RnMat3 invInertiaA, invInertiaB;
};

struct Constraints
{
	int indexA, indexB;
	SphericalAngular motor;
	SphericalAngularLimit lower, upper, swing;
	RnLinearConstraint3 linear;
};

static void SolveAngular( SphericalAngularLimit& row, RnVector3* a, RnVector3* b )
{
	float change = -row.mass * ( row.axis.Dot( b[1] - a[1] ) + row.bias );
	float old = row.lambda;
	row.lambda = std::max( row.lower, std::min( row.upper, old + change ) );
	a[1] = a[1] - row.angularA * (row.lambda - old);
	b[1] = b[1] + row.angularB * (row.lambda - old);
}

static void ProjectLimits( RnSphericalJoint& j )
{
	constexpr float slop = RnGeometryMath::Radians( 2 ), cap = RnGeometryMath::Radians( 8 );

	if ( j.twistEnabled )
	{
		const RelativeRotation q( j );
		float angle = q.LimitAngle( j.twist );
		float center = ( j.twist.lower + j.twist.upper ) * 0.5f;
		float lo = j.twist.lower - center, hi = j.twist.upper - center;

		if ( angle < lo - slop )
			ProjectAngular( j, q.Twist(), std::max( angle - lo + slop, -cap ) );
		else if ( angle > hi + slop )
			ProjectAngular( j, q.Twist(), std::min( angle - hi - slop, cap ) );
	}

	if ( j.swingEnabled )
	{
		// Recompute the cone after the twist correction has moved the bodies.
		const RelativeRotation q( j );
		float error = q.SwingAngle() - j.swing - slop;

		if ( error > 0 )
			ProjectAngular( j, q.SwingAxis(), std::min( error, cap ) );
	}
}

int gSphericalJointConstraintSize = rnConstraintStride<Constraints>();

int RnSphericalJoint::SaveVelocityConstraints( unsigned char* buffer )
{
	Constraints c;
	std::memcpy( &c, buffer, sizeof c );
	motorLambda = c.motor.lambda;
	lowerLambda = c.lower.lambda;
	upperLambda = c.upper.lambda;
	swingLambda = c.swing.lambda;
	linearLambda = c.linear.lambda;
	return gSphericalJointConstraintSize;
}

void RnSphericalJoint::ResetLambdas()
{
	motorLambda = linearLambda = {};
	lowerLambda = upperLambda = swingLambda = 0;
}

float RnSphericalJoint::GetConstraintForce( float dt ) const
{
	return linearLambda.Length() / dt;
}

float RnSphericalJoint::GetConstraintTorque( float dt ) const
{
	const Anchors p( *this );
	float arm = std::max( p.rA.Cross( linearLambda ).Length(), p.rB.Cross( linearLambda ).Length() );
	float motorTorque = motorLambda.Length();
	float twistTorque = lowerLambda + upperLambda;
	return std::sqrt( motorTorque*motorTorque + twistTorque*twistTorque + swingLambda*swingLambda + arm*arm ) / dt;
}

bool RnSphericalJoint::ProjectPositionConstraints()
{
	ProjectLimits( *this );

	if ( linearEnabled )
	{
		const Anchors p( *this );
		RnLinearConstraint3 row;
		rnCreateConstraint( row, bodies[0], p.rA, bodies[1], p.rB, {} );

		RnVector3 error = p.delta;

		if ( error.LengthSquared() > 64 )
			error *= (8 / error.Length());

		RnVector3 push = row.mass * error;
		bodies[0]->ApplyLinearPushAt( push, p.rA );
		bodies[1]->ApplyLinearPushAt( -push, p.rB );
	}

	return true;
}

int RnSphericalJoint::SolveVelocityConstraints( unsigned char* buffer, RnVector3* velocities )
{
	Constraints c;
	std::memcpy( &c, buffer, sizeof c );

	RnVector3* a = velocities + 2*c.indexA;
	RnVector3* b = velocities + 2*c.indexB;
	SphericalAngular& m = c.motor;
	RnVector3 old = m.lambda;
	RnVector3 soft{ m.gamma.x*old.x, m.gamma.y*old.y, m.gamma.z*old.z };
	RnVector3 error = b[1] - a[1] + m.bias + soft;
	m.lambda = old - m.mass * error;
	float length = m.lambda.Length();

	if ( length > m.maxLambda )
		m.lambda *= (m.maxLambda / length);

	RnVector3 change = m.lambda - old;
	a[1] = a[1] - m.invInertiaA * change;
	b[1] = b[1] + m.invInertiaB * change;

	for ( SphericalAngularLimit* limit : { &c.lower, &c.upper, &c.swing } )
		SolveAngular( *limit, a, b );

	RnLinearConstraint3& row = c.linear;
	RnVector3 impulse = -(row.mass * RelativeVelocity( a, b, row.rA, row.rB ));
	row.lambda += impulse;
	a[0] = a[0] - impulse * row.invMassA;
	b[0] = b[0] + impulse * row.invMassB;
	a[1] = a[1] - row.invInertiaA * row.rA.Cross( impulse );
	b[1] = b[1] + row.invInertiaB * row.rB.Cross( impulse );
	std::memcpy( buffer, &c, sizeof c );
	return gSphericalJointConstraintSize;
}

int RnSphericalJoint::LoadVelocityConstraints( unsigned char* buffer, RnVector3* velocities, int ia, int ib, float dt )
{
	Constraints c{};
	c.indexA = ia;
	c.indexB = ib;
	const RnBody* a = bodies[0];
	const RnBody* b = bodies[1];
	const Anchors p( *this );
	const RelativeRotation q( *this );

	if ( motorEnabled )
	{
		const RnMat3 sum = CombinedInertia( a->inverseInertia, b->inverseInertia );
		c.motor = { -motor.speed, {}, AngularMass( sum ), motorLambda,
		            dt * motor.maxTorque, a->inverseInertia, b->inverseInertia };
	}

	if ( twistEnabled )
	{
		RnVector3 axis = q.Twist();
		float angle = q.LimitAngle( twist );
		float center = ( twist.lower + twist.upper ) * 0.5f;
		RnAngularConstraint1 row;
		rnCreateConstraint( row, a, b, axis, 0 );
		// Antiparallel axes can produce an undefined twist Jacobian.
		// Treat an undefined mass as zero.
		if ( std::isnan( row.mass ) )
			row.mass = 0;

		float lo = std::max( angle - ( twist.lower - center ), 0.f ) / dt;
		float hi = std::min( angle - ( twist.upper - center ), 0.f ) / dt;
		c.lower = { axis, lo, row.mass, lowerLambda, 0, FLT_MAX, row.angularA, row.angularB };
		c.upper = { axis, hi, row.mass, upperLambda, -FLT_MAX, 0, row.angularA, row.angularB };
	}

	if ( swingEnabled )
	{
		RnVector3 axis = q.SwingAxis();
		RnAngularConstraint1 row;
		rnCreateConstraint( row, a, b, axis, 0 );

		float bias = std::min( q.SwingAngle() - swing, 0.f ) / dt;
		c.swing = { axis, bias, row.mass, swingLambda, -FLT_MAX, 0, row.angularA, row.angularB };
	}

	if ( linearEnabled )
		rnCreateConstraint( c.linear, a, p.rA, b, p.rB, linearLambda );
	else
		linearLambda = {};

	RnVector3 torque = motorLambda + c.lower.axis * lowerLambda;
	torque += c.upper.axis * upperLambda;
	torque += c.swing.axis * swingLambda;
	RnVector3* va = velocities + 2*ia;
	RnVector3* vb = velocities + 2*ib;
	va[0] = va[0] - linearLambda * a->inverseMass;
	vb[0] = vb[0] + linearLambda * b->inverseMass;
	va[1] = va[1] - a->inverseInertia * (torque + p.rA.Cross( linearLambda ));
	vb[1] = vb[1] + b->inverseInertia * (torque + p.rB.Cross( linearLambda ));
	std::memcpy( buffer, &c, sizeof c );
	return gSphericalJointConstraintSize;
}

RnSphericalJoint::RnSphericalJoint( RnWorld* owner, RnBody* a, const RnTransform& frameA, RnBody* b, const RnTransform& frameB, bool collide )
	: RnJoint( owner, RnJointType::Spherical, a, frameA, b, frameB, collide )
{
}

void RnSphericalJoint::WakeBodies()
{
	bodies[0]->WakeUp();
	bodies[1]->WakeUp();
}

void RnSphericalJoint::EnableMotor()
{
	if ( motorEnabled )
		return;

	WakeBodies();
	motorEnabled = true;
	motorLambda = {};
}

void RnSphericalJoint::DisableMotor()
{
	if ( !motorEnabled )
		return;

	WakeBodies();
	motorEnabled = false;
	motorLambda = {};
}

bool RnSphericalJoint::IsMotorEnabled() const
{
	return motorEnabled;
}

const RnAngularMotor3& RnSphericalJoint::GetAngularMotor() const
{
	return motor;
}

void RnSphericalJoint::SetAngularMotor( const RnAngularMotor3& value )
{
	if ( value.speed.x == motor.speed.x && value.speed.y == motor.speed.y &&
	     value.speed.z == motor.speed.z && value.maxTorque == motor.maxTorque )
		return;
	WakeBodies();
	motorLambda = {};
	motor = value;
}

void RnSphericalJoint::SetMotorFriction( float friction )
{
	if ( friction <= 0 )
	{
		DisableMotor();
	}
	else if ( bodies[1]->type == RnBodyType::Dynamic )
	{
		float inv = bodies[1]->inverseMass;
		float mass = inv > 0 ? 1 / inv : 0;
		float radius = RnJointSolver::FrictionRadius( bodies[1]->localInertia, inv );
		float arm = (bodies[1]->localMassCenter - frames[1].position).Length();
		EnableMotor();
		SetAngularMotor( { {}, std::max( radius, arm ) * ( world->gravity.Length() * mass * friction ) } );
	}
}

float RnSphericalJoint::GetMotorTorque( float dt ) const
{
	return motorLambda.Length() / dt;
}

void RnSphericalJoint::EnableTwistLimit()
{
	if ( twistEnabled )
		return;

	WakeBodies();
	twistEnabled = true;
	lowerLambda = upperLambda = 0;
}

void RnSphericalJoint::DisableTwistLimit()
{
	if ( !twistEnabled )
		return;

	WakeBodies();
	twistEnabled = false;
	lowerLambda = upperLambda = 0;
}

bool RnSphericalJoint::IsTwistLimitEnabled() const
{
	return twistEnabled;
}

RnLimit RnSphericalJoint::GetTwistLimit() const
{
	return twist;
}

void RnSphericalJoint::SetTwistLimit( const RnLimit& value )
{
	if ( value.lower == twist.lower && value.upper == twist.upper )
		return;

	WakeBodies();
	lowerLambda = upperLambda = 0;
	twist = value;
}

float RnSphericalJoint::GetTwistAngle() const
{
	return RelativeRotation( *this ).Angle();
}

float RnSphericalJoint::GetTwistLimitTorque( float dt ) const
{
	return std::abs( lowerLambda + upperLambda ) / dt;
}

void RnSphericalJoint::EnableSwingLimit()
{
	if ( swingEnabled )
		return;

	WakeBodies();
	swingEnabled = true;
	swingLambda = 0;
}

void RnSphericalJoint::DisableSwingLimit()
{
	if ( !swingEnabled )
		return;

	WakeBodies();
	swingEnabled = false;
	swingLambda = 0;
}

bool RnSphericalJoint::IsSwingLimitEnabled() const
{
	return swingEnabled;
}

float RnSphericalJoint::GetSwingLimit() const
{
	return swing;
}

void RnSphericalJoint::SetSwingLimit( float value )
{
	if ( value == swing )
		return;

	WakeBodies();
	swingLambda = 0;
	swing = value;
}

float RnSphericalJoint::GetSwingAngle() const
{
	return RelativeRotation( *this ).SwingAngle();
}

float RnSphericalJoint::GetSwingLimitTorque( float dt ) const
{
	return std::abs( swingLambda ) / dt;
}

RnSphericalJoint::~RnSphericalJoint() = default;
