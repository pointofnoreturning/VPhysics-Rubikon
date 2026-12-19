//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#include "rubikon/prismaticjoint.h"
#include "constraintsizes.h"
#include "rubikon/body.h"
#include "jointsolver.inl"
#include "rubikon/rnmath.h"
#include "rubikon/world.h"
#include <cstring>

using RnSolverMath::RelativeVelocity;
using RnJointSolver::SolveLinear;

struct PrismaticAxial
{
	int indexA, indexB;
	RnSoftLinearConstraint1 motor;
	RnLinearLimitConstraint lower, upper;
};

struct PrismaticScalar
{
	PrismaticAxial axial;
	RnMat3 mass;
	RnVector3 angular;
	RnMat3 inertiaA, inertiaB;
	RnLinearConstraint1 x, y;
};

struct PrismaticBlock
{
	PrismaticAxial axial;
	RnVector3 x, y, rA, rB;
	float mass[25];
	RnVector3 angular;
	float lambdaX, lambdaY;
	float invMassA, invMassB;
	RnMat3 inertiaA, inertiaB;
};

struct PrismaticAnchors
{
	explicit PrismaticAnchors( const RnJoint& j )
	{
		RnVector3 point = j.GetOrigin2();
		delta = point - j.GetOrigin1();
		// The first lever arm follows the slider to the second anchor.
		rA = point - j.bodies[0]->worldMassCenter;
		rB = point - j.bodies[1]->worldMassCenter;
		RnQuaternion q = j.GetBasis1();
		x = q.Rotate( { 1, 0, 0 } );
		y = q.Rotate( { 0, 1, 0 } );
		z = q.Rotate( { 0, 0, 1 } );
	}

	RnVector3 delta, rA, rB, x, y, z;
};

static RnMat3 AngularMass( const RnMat3& a, const RnMat3& b )
{
	auto column = [&]( RnVector3 v ) { return a * v + b * v; };
	return RnGeometryMath::InverseColumns( column( {1,0,0} ), column( {0,1,0} ), column( {0,0,1} ) );
}

static RnVector3 AngularError( const RnJoint& j )
{
	RnQuaternion a = j.GetBasis1(), b = j.GetBasis2();
	RnVector3 u{ a.x, a.y, a.z }, v{ b.x, b.y, b.z };
	// Shortest rotation from frame A to B, twice the quaternion vector.
	RnVector3 error = v * a.w - u * b.w + u.Cross( v );
	return error * (a.w*b.w + u.Dot( v ) < 0 ? -2 : 2);
}

static void LoadAxial( RnPrismaticJoint& j, PrismaticAxial& c, const PrismaticAnchors& p, RnVector3* velocities, int ia, int ib, float dt )
{
	c.indexA = ia;
	c.indexB = ib;
	const RnBody* a = j.bodies[0];
	const RnBody* b = j.bodies[1];

	if ( !j.linearEnabled )
		j.motorLambda = j.lowerLambda = j.upperLambda = j.xLambda = j.yLambda = 0;

	if ( j.linearEnabled && j.motorEnabled )
		rnCreateConstraint( c.motor, a, p.rA, b, p.rB, p.z, -j.motor.speed, 0, j.motorLambda, dt*j.motor.maxForce );

	if ( j.linearEnabled && j.limitEnabled )
	{
		float t = p.delta.Dot( p.z );
		rnCreateConstraint( c.lower, a, p.rA, b, p.rB, std::max( t-j.limit.lower, 0.f )/dt, p.z, j.lowerLambda, 0, FLT_MAX );

		rnCreateConstraint( c.upper, a, p.rA, b, p.rB, std::min( t-j.limit.upper, 0.f )/dt, p.z, j.upperLambda, -FLT_MAX, 0 );
	}

	// Both solvers warm start along the slide axis first.
	RnVector3 force = p.z * (j.motorLambda + j.lowerLambda + j.upperLambda) + p.x * j.xLambda + p.y * j.yLambda;

	RnVector3* va = velocities + 2*ia;
	RnVector3* vb = velocities + 2*ib;
	va[0] = va[0] - force * a->inverseMass;
	vb[0] = vb[0] + force * b->inverseMass;
	va[1] = va[1] - a->inverseInertia * (j.angularLambda + p.rA.Cross( force ));
	vb[1] = vb[1] + b->inverseInertia * (j.angularLambda + p.rB.Cross( force ));
}

static void SolveAxial( PrismaticAxial& c, RnVector3* a, RnVector3* b )
{
	rnSolveConstraint( c.motor, a[0], a[1], b[0], b[1] );
	rnSolveConstraint( c.lower, a[0], a[1], b[0], b[1] );
	rnSolveConstraint( c.upper, a[0], a[1], b[0], b[1] );
}

static void ProjectLinear( RnJoint& j, const PrismaticAnchors& p, RnVector3 axis, float error )
{
	RnLinearConstraint1 c;
	rnCreateConstraint( c, j.bodies[0], p.rA, j.bodies[1], p.rB, axis, 0 );

	if ( c.mass == 0 )
		return;

	RnVector3 push = axis * (-std::clamp( error, -8.f, 8.f ) * c.mass);
	j.bodies[0]->ApplyLinearPushAt( -push, p.rA );
	j.bodies[1]->ApplyLinearPushAt( push, p.rB );
}

static void ProjectLimit( RnPrismaticJoint& j )
{
	if ( !j.linearEnabled || !j.limitEnabled )
		return;

	const PrismaticAnchors p( j );
	float t = p.delta.Dot( p.z );
	constexpr float slop = RnGeometryMath::LinearSlop;

	if ( t < j.limit.lower - slop )
		ProjectLinear( j, p, p.z, t - j.limit.lower + slop );
	else if ( t > j.limit.upper + slop )
		ProjectLinear( j, p, p.z, t - j.limit.upper - slop );
}

// Assemble J M^-1 J^T for the three angular rows followed by the two slide normals.
static void BuildBlock( PrismaticBlock& c, const RnJoint& j, const PrismaticAnchors& p )
{
	c.x = p.x;
	c.y = p.y;
	RnJointSolver::LoadBlockMass( c, j, p );
	const RnVector3 linear[5] = { {}, {}, {}, p.x, p.y };
	const RnVector3 axes[3] = { {1,0,0}, {0,1,0}, {0,0,1} };
	RnVector3 a[5], b[5];

	for ( int i = 0; i < 5; ++i )
	{
		a[i] = i < 3 ? axes[i] : p.rA.Cross( linear[i] );
		b[i] = i < 3 ? axes[i] : p.rB.Cross( linear[i] );
	}

	float matrix[25];

	for ( int i = 0; i < 5; ++i )
		for ( int k = 0; k < 5; ++k )
			matrix[5*i+k] = a[i].Dot( c.inertiaA * a[k] ) + b[i].Dot( c.inertiaB * b[k] )
			              + ( i == k && i >= 3 ? c.invMassA + c.invMassB : 0 );

	rnInvert( c.mass, matrix, 5, 5 );
}

struct PrismaticImpulse
{
	PrismaticImpulse( const PrismaticBlock& c, RnVector3 rotation, RnVector3 translation )
	{
		const float error[5] = { rotation.x, rotation.y, rotation.z, c.x.Dot( translation ), c.y.Dot( translation ) };

		float change[5]{};

		for ( int i = 0; i < 5; ++i )
			for ( int k = 0; k < 5; ++k )
				change[i] -= c.mass[5*i+k] * error[k];

		angular = { change[0], change[1], change[2] };
		x = change[3];
		y = change[4];
		linear = c.x * x + c.y * y;
	}

	RnVector3 Torque( RnVector3 r ) const
	{
		return angular + r.Cross( linear );
	}

	RnVector3 linear, angular;
	float x, y;
};

int gPrismaticBlockJointConstraintSize = rnConstraintStride<PrismaticBlock>();
int gPrismaticJointConstraintSize = rnConstraintStride<PrismaticScalar>();

int RnPrismaticJoint::SaveVelocityConstraints( unsigned char* buffer )
{
	PrismaticScalar c;
	std::memcpy( &c, buffer, sizeof c );
	motorLambda = c.axial.motor.lambda;
	lowerLambda = c.axial.lower.lambda;
	upperLambda = c.axial.upper.lambda;
	angularLambda = c.angular;
	xLambda = c.x.lambda;
	yLambda = c.y.lambda;
	return gPrismaticJointConstraintSize;
}

bool RnPrismaticBlockJoint::IsBlockSolved() const
{
	return true;
}

void RnPrismaticJoint::ResetLambdas()
{
	motorLambda = lowerLambda = upperLambda = xLambda = yLambda = 0;
	angularLambda = {};
}

float RnPrismaticJoint::GetConstraintForce( float dt ) const
{
	return std::sqrt( xLambda*xLambda + yLambda*yLambda ) / dt;
}

float RnPrismaticJoint::GetConstraintTorque( float dt ) const
{
	return angularLambda.Length() / dt;
}

bool RnPrismaticJoint::ProjectPositionConstraints()
{
	ProjectLimit( *this );

	RnMat3 mass = AngularMass( bodies[0]->inverseInertia, bodies[1]->inverseInertia );
	RnVector3 torque = mass * AngularError( *this );
	bodies[0]->ApplyAngularPush( torque );
	bodies[1]->ApplyAngularPush( -torque );

	if ( linearEnabled )
	{
		const PrismaticAnchors first( *this );
		ProjectLinear( *this, first, first.x, first.delta.Dot( first.x ) );
		const PrismaticAnchors second( *this );
		ProjectLinear( *this, second, second.y, second.delta.Dot( second.y ) );
	}

	return true;
}

int RnPrismaticBlockJoint::SaveVelocityConstraints( unsigned char* buffer )
{
	if ( !linearEnabled )
		return RnPrismaticJoint::SaveVelocityConstraints( buffer );

	PrismaticBlock c;
	std::memcpy( &c, buffer, sizeof c );
	motorLambda = c.axial.motor.lambda;
	lowerLambda = c.axial.lower.lambda;
	upperLambda = c.axial.upper.lambda;
	angularLambda = c.angular;
	xLambda = c.lambdaX;
	yLambda = c.lambdaY;
	return gPrismaticBlockJointConstraintSize;
}

bool RnPrismaticBlockJoint::ProjectPositionConstraints()
{
	if ( !linearEnabled )
		return RnPrismaticJoint::ProjectPositionConstraints();

	ProjectLimit( *this );
	const PrismaticAnchors p( *this );
	PrismaticBlock c;
	BuildBlock( c, *this, p );
	const PrismaticImpulse push( c, AngularError( *this ), p.delta );
	bodies[0]->ApplyLinearPush( -push.linear );
	bodies[0]->ApplyAngularPush( -push.Torque( p.rA ) );
	bodies[1]->ApplyLinearPush( push.linear );
	bodies[1]->ApplyAngularPush( push.Torque( p.rB ) );
	return true;
}

int RnPrismaticJoint::LoadVelocityConstraints( unsigned char* buffer, RnVector3* velocities, int ia, int ib, float dt )
{
	PrismaticScalar c{};
	const PrismaticAnchors p( *this );
	LoadAxial( *this, c.axial, p, velocities, ia, ib, dt );
	c.inertiaA = bodies[0]->inverseInertia;
	c.inertiaB = bodies[1]->inverseInertia;
	c.mass = AngularMass( c.inertiaA, c.inertiaB );
	c.angular = angularLambda;

	if ( linearEnabled )
	{
		rnCreateConstraint( c.x, bodies[0], p.rA, bodies[1], p.rB, p.x, xLambda );
		rnCreateConstraint( c.y, bodies[0], p.rA, bodies[1], p.rB, p.y, yLambda );
	}

	std::memcpy( buffer, &c, sizeof c );
	return gPrismaticJointConstraintSize;
}

int RnPrismaticBlockJoint::LoadVelocityConstraints( unsigned char* buffer, RnVector3* velocities, int ia, int ib, float dt )
{
	if ( !linearEnabled )
		return RnPrismaticJoint::LoadVelocityConstraints( buffer, velocities, ia, ib, dt );

	PrismaticBlock c{};
	const PrismaticAnchors p( *this );
	LoadAxial( *this, c.axial, p, velocities, ia, ib, dt );
	BuildBlock( c, *this, p );
	c.angular = angularLambda;
	c.lambdaX = xLambda;
	c.lambdaY = yLambda;
	std::memcpy( buffer, &c, sizeof c );
	return gPrismaticBlockJointConstraintSize;
}

int RnPrismaticJoint::SolveVelocityConstraints( unsigned char* buffer, RnVector3* velocities )
{
	PrismaticScalar c;
	std::memcpy( &c, buffer, sizeof c );

	RnVector3* a = velocities + 2*c.axial.indexA;
	RnVector3* b = velocities + 2*c.axial.indexB;
	SolveAxial( c.axial, a, b );

	RnVector3 impulse = c.mass * (a[1] - b[1]);
	c.angular += impulse;
	a[1] = a[1] - c.inertiaA * impulse;
	b[1] = b[1] + c.inertiaB * impulse;
	SolveLinear( c.x, a, b );
	SolveLinear( c.y, a, b );
	std::memcpy( buffer, &c, sizeof c );
	return gPrismaticJointConstraintSize;
}

int RnPrismaticBlockJoint::SolveVelocityConstraints( unsigned char* buffer, RnVector3* velocities )
{
	if ( !linearEnabled )
		return RnPrismaticJoint::SolveVelocityConstraints( buffer, velocities );

	PrismaticBlock c;
	std::memcpy( &c, buffer, sizeof c );

	RnVector3* a = velocities + 2*c.axial.indexA;
	RnVector3* b = velocities + 2*c.axial.indexB;
	SolveAxial( c.axial, a, b );
	const PrismaticImpulse push( c, b[1] - a[1], RelativeVelocity( a, b, c.rA, c.rB ) );
	c.angular += push.angular;
	c.lambdaX += push.x;
	c.lambdaY += push.y;
	a[0] = a[0] - push.linear * c.invMassA;
	b[0] = b[0] + push.linear * c.invMassB;
	a[1] = a[1] - c.inertiaA * push.Torque( c.rA );
	b[1] = b[1] + c.inertiaB * push.Torque( c.rB );
	std::memcpy( buffer, &c, sizeof c );
	return gPrismaticBlockJointConstraintSize;
}

RnPrismaticJoint::RnPrismaticJoint( RnWorld* owner, RnBody* a, const RnTransform& frameA, RnBody* b, const RnTransform& frameB, bool collide )
	: RnJoint( owner, RnJointType::Prismatic, a, frameA, b, frameB, collide )
{
}

void RnPrismaticJoint::WakeBodies()
{
	bodies[0]->WakeUp();
	bodies[1]->WakeUp();
}

void RnPrismaticJoint::EnableMotor()
{
	if ( motorEnabled )
		return;

	WakeBodies();
	motorEnabled = true;
	motorLambda = 0;
}

void RnPrismaticJoint::DisableMotor()
{
	if ( !motorEnabled )
		return;

	WakeBodies();
	motorEnabled = false;
	motorLambda = 0;
}

bool RnPrismaticJoint::IsMotorEnabled() const
{
	return motorEnabled;
}

RnLinearMotor1 RnPrismaticJoint::GetLinearMotor() const
{
	return motor;
}

void RnPrismaticJoint::SetLinearMotor( const RnLinearMotor1& value )
{
	if ( value.speed == motor.speed && value.maxForce == motor.maxForce )
		return;

	WakeBodies();
	motorLambda = 0;
	motor = value;
}

void RnPrismaticJoint::SetMotorFriction( float friction )
{
	if ( friction <= 0 )
	{
		DisableMotor();
	}
	else if ( bodies[1]->type == RnBodyType::Dynamic )
	{
		float inv = bodies[1]->inverseMass;
		float mass = inv > 0 ? 1 / inv : 0;
		EnableMotor();
		SetLinearMotor( { 0, world->gravity.Length() * mass * friction } );
	}
}

float RnPrismaticJoint::GetMotorForce( float dt ) const
{
	return std::abs( motorLambda ) / dt;
}

void RnPrismaticJoint::EnableLimit()
{
	if ( limitEnabled )
		return;

	WakeBodies();
	limitEnabled = true;
	lowerLambda = upperLambda = 0;
}

void RnPrismaticJoint::DisableLimit()
{
	if ( !limitEnabled )
		return;

	WakeBodies();
	limitEnabled = false;
	lowerLambda = upperLambda = 0;
}

bool RnPrismaticJoint::IsLimitEnabled() const
{
	return limitEnabled;
}

RnLimit RnPrismaticJoint::GetLimit() const
{
	return limit;
}

void RnPrismaticJoint::SetLimit( const RnLimit& value )
{
	if ( value.lower == limit.lower && value.upper == limit.upper )
		return;

	WakeBodies();
	lowerLambda = upperLambda = 0;
	limit = value;
}

float RnPrismaticJoint::GetTranslation() const
{
	return (GetOrigin2() - GetOrigin1()).Dot( GetBasis1().Rotate( { 0, 0, 1 } ) );
}

float RnPrismaticJoint::GetLimitForce( float dt ) const
{
	return std::abs( lowerLambda + upperLambda ) / dt;
}

RnPrismaticBlockJoint::RnPrismaticBlockJoint( RnWorld* owner, RnBody* a, const RnTransform& frameA, RnBody* b, const RnTransform& frameB, bool collide )
	: RnPrismaticJoint( owner, a, frameA, b, frameB, collide )
{
}

RnPrismaticJoint::~RnPrismaticJoint() = default;

RnPrismaticBlockJoint::~RnPrismaticBlockJoint() = default;
