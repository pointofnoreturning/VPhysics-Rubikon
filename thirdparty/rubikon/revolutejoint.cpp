//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#include "rubikon/revolutejoint.h"
#include "constraintsizes.h"
#include "rubikon/body.h"
#include "jointsolver.inl"
#include "rubikon/rnmath.h"
#include "rubikon/world.h"
#include <cstring>

using RnSolverMath::RelativeVelocity;
using RnJointSolver::SolveAngular;
using RnJointSolver::CombinedInertia;
using RnJointSolver::Anchors;
using RnJointSolver::RelativeRotation;
using RnJointSolver::ProjectAngular;

struct RevoluteAngularLimit
{
	RnVector3 axis;
	float bias, mass, lambda, lower, upper;
	RnVector3 angularA, angularB;
};

struct RevoluteAxial
{
	int indexA, indexB;
	RnSoftAngularConstraint1 motor;
	RevoluteAngularLimit lower, upper;
};

struct RevoluteScalar
{
	RevoluteAxial axial;
	RnAngularConstraint1 x, y;
	RnLinearConstraint3 linear;
};

struct RevoluteBlock
{
	RevoluteAxial axial;
	RnVector3 x, y, rA, rB;
	float mass[25];
	float lambdaX, lambdaY;
	RnVector3 linear;
	float invMassA, invMassB;
	RnMat3 inertiaA, inertiaB;
};

static void LoadAxial( RnRevoluteJoint& j, RevoluteAxial& c, const RelativeRotation& q, int ia, int ib, float dt )
{
	c.indexA = ia;
	c.indexB = ib;
	const RnBody* a = j.bodies[0];
	const RnBody* b = j.bodies[1];
	RnVector3 axis = q.Twist();

	if ( j.motorEnabled )
		rnCreateConstraint( c.motor, a, b, axis, -j.motor.speed, 0, j.motorLambda, dt*j.motor.maxTorque );

	if ( j.limitEnabled )
	{
		float angle = q.LimitAngle( j.limit );
		float center = ( j.limit.lower + j.limit.upper ) * 0.5f;
		RnAngularConstraint1 row;
		rnCreateConstraint( row, a, b, axis, 0 );

		float lo = std::max( angle - ( j.limit.lower - center ), 0.f ) / dt;
		float hi = std::min( angle - ( j.limit.upper - center ), 0.f ) / dt;
		c.lower = { axis, lo, row.mass, j.lowerLambda, 0, FLT_MAX, row.angularA, row.angularB };
		c.upper = { axis, hi, row.mass, j.upperLambda, -FLT_MAX, 0, row.angularA, row.angularB };
	}
}

static void WarmStart( const RnRevoluteJoint& j, const RevoluteAxial& c, const Anchors& p, RnVector3 x, RnVector3 y, RnVector3* velocities )
{
	RnVector3 torque = c.motor.axis * j.motorLambda + c.lower.axis * j.lowerLambda + c.upper.axis * j.upperLambda + x * j.xLambda + y * j.yLambda;

	RnVector3* a = velocities + 2*c.indexA;
	RnVector3* b = velocities + 2*c.indexB;
	a[0] = a[0] - j.linearLambda * j.bodies[0]->inverseMass;
	b[0] = b[0] + j.linearLambda * j.bodies[1]->inverseMass;
	a[1] = a[1] - j.bodies[0]->inverseInertia * (torque + p.rA.Cross( j.linearLambda ));
	b[1] = b[1] + j.bodies[1]->inverseInertia * (torque + p.rB.Cross( j.linearLambda ));
}

static void SolveAxial( RevoluteAxial& c, RnVector3* a, RnVector3* b )
{
	RnSoftAngularConstraint1& m = c.motor;
	SolveAngular( m, a, b, m.bias + m.gamma*m.lambda, -m.maxLambda, m.maxLambda );

	for ( RevoluteAngularLimit* row : { &c.lower, &c.upper } )
		SolveAngular( *row, a, b, row->bias, row->lower, row->upper );
}

static void ProjectLimit( RnRevoluteJoint& j )
{
	if ( !j.limitEnabled )
		return;

	const RelativeRotation q( j );
	float angle = q.LimitAngle( j.limit );
	float center = ( j.limit.lower + j.limit.upper ) * 0.5f;
	float lo = j.limit.lower - center, hi = j.limit.upper - center;
	constexpr float slop = RnGeometryMath::Radians( 2 ), cap = RnGeometryMath::Radians( 8 );

	if ( angle < lo - slop )
		ProjectAngular( j, q.Twist(), std::max( angle - lo + slop, -cap ) );
	else if ( angle > hi + slop )
		ProjectAngular( j, q.Twist(), std::min( angle - hi - slop, cap ) );
}

static void BuildBlock( RevoluteBlock& c, const RnJoint& j, const Anchors& p, const RelativeRotation& q )
{
	c.x = q.SwingX();
	c.y = q.SwingY();
	RnJointSolver::LoadBlockMass( c, j, p );
	// Assemble the swing, coupling and anchor blocks in this summation order.
	const RnVector3 swing[2] = { c.x, c.y };
	const RnVector3 axes[3] = { {1,0,0}, {0,1,0}, {0,0,1} };
	RnMat3 inertia = CombinedInertia( c.inertiaA, c.inertiaB );
	float matrix[25];

	for ( int i = 0; i < 2; ++i )
		for ( int k = i; k < 2; ++k )
			matrix[5*i+k] = matrix[5*k+i] = (inertia * swing[i]).Dot( swing[k] );

	for ( int i = 0; i < 3; ++i )
	{
		RnVector3 a = p.rA.Cross( axes[i] ) * c.inertiaA;
		RnVector3 b = p.rB.Cross( axes[i] ) * c.inertiaB;

		for ( int k = 0; k < 2; ++k )
			matrix[5*(i+2)+k] = matrix[5*k+i+2] = swing[k].Dot( a + b );

		for ( int k = 0; k < 3; ++k )
		{
			float mass = i == k ? c.invMassA + c.invMassB : 0;
			matrix[5*(k+2)+i+2] = mass + a.Dot( p.rA.Cross( axes[k] ) ) + b.Dot( p.rB.Cross( axes[k] ) );
		}
	}

	rnInvert( c.mass, matrix, 5, 5 );
}

struct RevoluteImpulse
{
	RevoluteImpulse( const RevoluteBlock& c, float ex, float ey, RnVector3 delta )
	{
		const float error[5] = { ex, ey, delta.x, delta.y, delta.z };
		float change[5]{};

		for ( int i = 0; i < 5; ++i )
			for ( int k = 0; k < 5; ++k )
				change[i] -= c.mass[5*k+i] * error[k];

		x = change[0];
		y = change[1];
		angular = c.x * x + c.y * y;
		linear = { change[2], change[3], change[4] };
	}

	RnVector3 Torque( RnVector3 r ) const
	{
		return angular + r.Cross( linear );
	}

	RnVector3 linear, angular;
	float x, y;
};

int gRevoluteBlockJointConstraintSize = rnConstraintStride<RevoluteBlock>();
int gRevoluteJointConstraintSize = rnConstraintStride<RevoluteScalar>();

int RnRevoluteJoint::SaveVelocityConstraints( unsigned char* buffer )
{
	RevoluteScalar c;
	std::memcpy( &c, buffer, sizeof c );
	motorLambda = c.axial.motor.lambda;
	lowerLambda = c.axial.lower.lambda;
	upperLambda = c.axial.upper.lambda;
	linearLambda = c.linear.lambda;
	xLambda = c.x.lambda;
	yLambda = c.y.lambda;
	return gRevoluteJointConstraintSize;
}

bool RnRevoluteBlockJoint::IsBlockSolved() const
{
	return true;
}

void RnRevoluteJoint::ResetLambdas()
{
	motorLambda = lowerLambda = upperLambda = xLambda = yLambda = 0;
	linearLambda = {};
}

float RnRevoluteJoint::GetConstraintTorque( float dt ) const
{
	float axial = motorLambda + lowerLambda + upperLambda;
	return std::sqrt( axial*axial + xLambda*xLambda + yLambda*yLambda ) / dt;
}

float RnRevoluteJoint::GetConstraintForce( float dt ) const
{
	return linearLambda.Length() / dt;
}

bool RnRevoluteJoint::ProjectPositionConstraints()
{
	ProjectLimit( *this );
	const RelativeRotation first( *this );
	ProjectAngular( *this, first.SwingX(), first.v.x );
	const RelativeRotation second( *this );
	ProjectAngular( *this, second.SwingY(), second.v.y );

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

int RnRevoluteBlockJoint::SaveVelocityConstraints( unsigned char* buffer )
{
	if ( !linearEnabled )
		return RnRevoluteJoint::SaveVelocityConstraints( buffer );

	RevoluteBlock c;
	std::memcpy( &c, buffer, sizeof c );
	motorLambda = c.axial.motor.lambda;
	lowerLambda = c.axial.lower.lambda;
	upperLambda = c.axial.upper.lambda;
	linearLambda = c.linear;
	xLambda = c.lambdaX;
	yLambda = c.lambdaY;
	return gRevoluteBlockJointConstraintSize;
}

bool RnRevoluteBlockJoint::ProjectPositionConstraints()
{
	if ( !linearEnabled )
		return RnRevoluteJoint::ProjectPositionConstraints();

	ProjectLimit( *this );
	const Anchors p( *this );
	RevoluteBlock c;
	const RelativeRotation q( *this );
	BuildBlock( c, *this, p, q );
	const RevoluteImpulse push( c, q.v.x, q.v.y, p.delta );
	bodies[0]->ApplyLinearPush( -push.linear );
	bodies[0]->ApplyAngularPush( -push.Torque( p.rA ) );
	bodies[1]->ApplyLinearPush( push.linear );
	bodies[1]->ApplyAngularPush( push.Torque( p.rB ) );
	return true;
}

int RnRevoluteJoint::LoadVelocityConstraints( unsigned char* buffer, RnVector3* velocities, int ia, int ib, float dt )
{
	RevoluteScalar c{};
	const Anchors p( *this );
	const RelativeRotation q( *this );
	LoadAxial( *this, c.axial, q, ia, ib, dt );
	rnCreateConstraint( c.x, bodies[0], bodies[1], q.SwingX(), xLambda );
	rnCreateConstraint( c.y, bodies[0], bodies[1], q.SwingY(), yLambda );

	if ( linearEnabled )
		rnCreateConstraint( c.linear, bodies[0], p.rA, bodies[1], p.rB, linearLambda );
	else
		linearLambda = {};

	WarmStart( *this, c.axial, p, c.x.axis, c.y.axis, velocities );
	std::memcpy( buffer, &c, sizeof c );
	return gRevoluteJointConstraintSize;
}

int RnRevoluteBlockJoint::LoadVelocityConstraints( unsigned char* buffer, RnVector3* velocities, int ia, int ib, float dt )
{
	if ( !linearEnabled )
		return RnRevoluteJoint::LoadVelocityConstraints( buffer, velocities, ia, ib, dt );

	RevoluteBlock c{};
	const Anchors p( *this );
	const RelativeRotation q( *this );
	LoadAxial( *this, c.axial, q, ia, ib, dt );
	BuildBlock( c, *this, p, q );
	c.linear = linearLambda;
	c.lambdaX = xLambda;
	c.lambdaY = yLambda;
	WarmStart( *this, c.axial, p, c.x, c.y, velocities );
	std::memcpy( buffer, &c, sizeof c );
	return gRevoluteBlockJointConstraintSize;
}

int RnRevoluteJoint::SolveVelocityConstraints( unsigned char* buffer, RnVector3* velocities )
{
	RevoluteScalar c;
	std::memcpy( &c, buffer, sizeof c );

	RnVector3* a = velocities + 2*c.axial.indexA;
	RnVector3* b = velocities + 2*c.axial.indexB;
	SolveAxial( c.axial, a, b );

	for ( RnAngularConstraint1* swing : { &c.x, &c.y } )
	{
		float change = -swing->mass * swing->axis.Dot( b[1] - a[1] );
		swing->lambda += change;
		a[1] = a[1] - swing->angularA * change;
		b[1] = b[1] + swing->angularB * change;
	}

	RnLinearConstraint3& row = c.linear;
	RnVector3 impulse = -(row.mass * RelativeVelocity( a, b, row.rA, row.rB ));
	row.lambda += impulse;
	a[0] = a[0] - impulse * row.invMassA;
	b[0] = b[0] + impulse * row.invMassB;
	a[1] = a[1] - row.invInertiaA * row.rA.Cross( impulse );
	b[1] = b[1] + row.invInertiaB * row.rB.Cross( impulse );
	std::memcpy( buffer, &c, sizeof c );
	return gRevoluteJointConstraintSize;
}

int RnRevoluteBlockJoint::SolveVelocityConstraints( unsigned char* buffer, RnVector3* velocities )
{
	if ( !linearEnabled )
		return RnRevoluteJoint::SolveVelocityConstraints( buffer, velocities );

	RevoluteBlock c;
	std::memcpy( &c, buffer, sizeof c );

	RnVector3* a = velocities + 2*c.axial.indexA;
	RnVector3* b = velocities + 2*c.axial.indexB;
	SolveAxial( c.axial, a, b );

	RnVector3 spin = b[1] - a[1];
	const RevoluteImpulse push( c, c.x.Dot( spin ), c.y.Dot( spin ), RelativeVelocity( a, b, c.rA, c.rB ) );
	c.linear += push.linear;
	c.lambdaX += push.x;
	c.lambdaY += push.y;
	a[0] = a[0] - push.linear * c.invMassA;
	b[0] = b[0] + push.linear * c.invMassB;
	a[1] = a[1] - c.inertiaA * push.Torque( c.rA );
	b[1] = b[1] + c.inertiaB * push.Torque( c.rB );
	std::memcpy( buffer, &c, sizeof c );
	return gRevoluteBlockJointConstraintSize;
}

RnRevoluteJoint::RnRevoluteJoint( RnWorld* owner, RnBody* a, const RnTransform& frameA, RnBody* b, const RnTransform& frameB, bool collide )
	: RnJoint( owner, RnJointType::Revolute, a, frameA, b, frameB, collide )
{
}

void RnRevoluteJoint::WakeBodies()
{
	bodies[0]->WakeUp();
	bodies[1]->WakeUp();
}

void RnRevoluteJoint::EnableMotor()
{
	if ( motorEnabled )
		return;

	WakeBodies();
	motorEnabled = true;
	motorLambda = 0;
}

void RnRevoluteJoint::DisableMotor()
{
	if ( !motorEnabled )
		return;

	WakeBodies();
	motorEnabled = false;
	motorLambda = 0;
}

bool RnRevoluteJoint::IsMotorEnabled() const
{
	return motorEnabled;
}

RnAngularMotor1 RnRevoluteJoint::GetAngularMotor() const
{
	return motor;
}

void RnRevoluteJoint::SetAngularMotor( const RnAngularMotor1& value )
{
	if ( value.speed == motor.speed && value.maxTorque == motor.maxTorque )
		return;

	WakeBodies();
	motorLambda = 0;
	motor = value;
}

void RnRevoluteJoint::SetMotorFriction( float friction )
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
		SetAngularMotor( { 0, std::max( radius, arm ) * ( world->gravity.Length() * mass * friction ) } );
	}
}

float RnRevoluteJoint::GetMotorTorque( float dt ) const
{
	return std::abs( motorLambda ) / dt;
}

void RnRevoluteJoint::EnableLimit()
{
	if ( limitEnabled )
		return;

	WakeBodies();
	limitEnabled = true;
	lowerLambda = upperLambda = 0;
}

void RnRevoluteJoint::DisableLimit()
{
	if ( !limitEnabled )
		return;

	WakeBodies();
	limitEnabled = false;
	lowerLambda = upperLambda = 0;
}

bool RnRevoluteJoint::IsLimitEnabled() const
{
	return limitEnabled;
}

RnLimit RnRevoluteJoint::GetLimit() const
{
	return limit;
}

void RnRevoluteJoint::SetLimit( const RnLimit& value )
{
	if ( value.lower == limit.lower && value.upper == limit.upper )
		return;

	WakeBodies();
	lowerLambda = upperLambda = 0;
	limit = value;
}

float RnRevoluteJoint::GetAngle() const
{
	return RelativeRotation( *this ).Angle();
}

float RnRevoluteJoint::GetLimitTorque( float dt ) const
{
	return std::abs( lowerLambda + upperLambda ) / dt;
}

RnRevoluteBlockJoint::RnRevoluteBlockJoint( RnWorld* owner, RnBody* a, const RnTransform& frameA, RnBody* b, const RnTransform& frameB, bool collide )
	: RnRevoluteJoint( owner, a, frameA, b, frameB, collide )
{
}

RnRevoluteJoint::~RnRevoluteJoint() = default;

RnRevoluteBlockJoint::~RnRevoluteBlockJoint() = default;
