//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#include "rubikon/rigidjoint.h"
#include "constraintsizes.h"
#include "rubikon/body.h"
#include "jointsolver.inl"
#include "rubikon/rnmath.h"
#include <cstring>

using RnSolverMath::RelativeVelocity;
using RnJointSolver::CombinedInertia;
using RnJointSolver::AngularMass;

struct RigidAngular
{
	RnVector3 bias, gamma;
	RnMat3 mass;
	RnVector3 lambda;
	float maxLambda;
	RnMat3 invInertiaA, invInertiaB;
};

struct RigidScalar
{
	int indexA, indexB;
	RigidAngular angular;
	RnSoftLinearConstraint3 linear;
};

struct RigidBlock
{
	int indexA, indexB;
	RnVector3 rA, rB;
	float bias[6], gamma[6], mass[36];
	RnVector3 angular, linear;
	float maxAngular, maxLinear;
	float invMassA, invMassB;
	RnMat3 inertiaA, inertiaB;
};

struct RigidAnchors
{
	explicit RigidAnchors( const RnRigidJoint& j )
	{
		RnVector3 a = j.GetOrigin1(), b = j.GetOrigin2();
		rA = a - j.bodies[0]->worldMassCenter;
		rB = b - j.bodies[1]->worldMassCenter;
		error = b - a - j.relative.position;
	}

	RnVector3 rA, rB, error;
};

static RnVector3 AngularError( const RnRigidJoint& j )
{
	RnQuaternion a = j.GetBasis1(), b = j.GetBasis2(), target = j.relative.orientation;
	RnVector3 u{ a.x,a.y,a.z }, v{ b.x,b.y,b.z }, t{ target.x,target.y,target.z };
	RnVector3 q = v.Cross( u ) + v * a.w - u * b.w;
	float w = u.Dot( v ) + a.w*b.w;

	if ( q.Dot( t ) + w*target.w < 0 )
	{
		q = -q;
		w = -w;
	}

	// Take a quaternion difference before converting to angular displacement.
	RnVector3 delta = (t - q) * 2;
	float dw = 2 * ( target.w - w );
	RnVector3 local = delta.Cross( -q ) + q * (-dw) + delta * w;
	return a.Rotate( -local );
}

static void Spring( RnVector3& bias, RnVector3& gamma, const RnMat3& mass, RnVector3 error, float frequency, float damping, float dt )
{
	float omega = RnGeometryMath::TwoPi * frequency;
	auto axis = [&]( float& b, float& g, float m, float e )
	{
		float ks = omega*omega * m * dt;
		g = 1 / ( ( 2*damping*omega*m + ks ) * dt );
		b = ks*g*e;
	};
	axis( bias.x, gamma.x, mass.elements[0], error.x );
	axis( bias.y, gamma.y, mass.elements[4], error.y );
	axis( bias.z, gamma.z, mass.elements[8], error.z );
}

static void BuildBlock( RigidBlock& c, const RnRigidJoint& j, const RigidAnchors& p )
{
	RnJointSolver::LoadBlockMass( c, j, p );
	float matrix[36];
	const RnVector3 axes[] = { {1,0,0}, {0,1,0}, {0,0,1} };

	for ( int i = 0; i < 3; ++i )
	{
		RnVector3 a = p.rA.Cross( axes[i] ) * c.inertiaA;
		RnVector3 b = p.rB.Cross( axes[i] ) * c.inertiaB;

		for ( int k = 0; k < 3; ++k )
		{
			matrix[6*i+k] = c.inertiaA.elements[3*i+k] + c.inertiaB.elements[3*i+k];
			matrix[6*k+i+3] = matrix[6*(i+3)+k] = axes[k].Dot( a + b );
			float mass = i == k ? c.invMassA + c.invMassB : 0;
			matrix[6*(k+3)+i+3] = mass + a.Dot( p.rA.Cross( axes[k] ) ) + b.Dot( p.rB.Cross( axes[k] ) );
		}
	}

	rnInvert( c.mass, matrix, 6, 6 );
}

struct RigidImpulse
{
	RigidImpulse( const RigidBlock& c, RnVector3 spin, RnVector3 speed )
	{
		float error[] = { spin.x,spin.y,spin.z,speed.x,speed.y,speed.z };
		const float old[] = { c.angular.x,c.angular.y,c.angular.z,c.linear.x,c.linear.y,c.linear.z };
		float change[6]{};

		for ( int i = 0; i < 6; ++i )
		{
			error[i] = error[i] + c.bias[i] + c.gamma[i]*old[i];

			for ( int k = 0; k < 6; ++k )
				change[k] -= c.mass[6*i+k]*error[i];
		}

		angular = { change[0],change[1],change[2] };
		linear = { change[3],change[4],change[5] };
	}

	RnVector3 angular, linear;
};

static void Apply( RnVector3* a, RnVector3* b, RnVector3 angular, RnVector3 linear, RnVector3 rA, RnVector3 rB, float massA, float massB,
            const RnMat3& inertiaA, const RnMat3& inertiaB )
{
	a[0] = a[0] - linear * massA;
	b[0] = b[0] + linear * massB;
	a[1] = a[1] - inertiaA * (angular + rA.Cross( linear ));
	b[1] = b[1] + inertiaB * (angular + rB.Cross( linear ));
}

static void WarmStart( const RnRigidJoint& j, const RigidAnchors& p, RnVector3* velocities, int ia, int ib )
{
	const RnBody* a = j.bodies[0];
	const RnBody* b = j.bodies[1];
	Apply( velocities + 2*ia, velocities + 2*ib, j.angularLambda, j.linearLambda, p.rA, p.rB,
	       a->inverseMass, b->inverseMass, a->inverseInertia, b->inverseInertia );
}

static RnVector3 Accumulate( RnVector3& lambda, RnVector3 change, float limit, bool block = false )
{
	RnVector3 old = lambda;
	lambda = old + change;
	float length = lambda.Length();

	if ( length > limit )
		lambda = block ? lambda.Unit() * limit : lambda * (limit/length);

	return lambda - old;
}

template<class Row>
static RnVector3 Solve( Row& row, RnVector3 velocity )
{
	RnVector3 soft{ row.gamma.x*row.lambda.x, row.gamma.y*row.lambda.y, row.gamma.z*row.lambda.z };
	RnVector3 error = velocity + row.bias + soft;
	return Accumulate( row.lambda, -(row.mass * error), row.maxLambda );
}

int gRigidBlockJointConstraintSize = rnConstraintStride<RigidBlock>();
int gRigidJointConstraintSize = rnConstraintStride<RigidScalar>();

int RnRigidJoint::SaveVelocityConstraints( unsigned char* buffer )
{
	RigidScalar c;
	std::memcpy( &c, buffer, sizeof c );
	angularLambda = c.angular.lambda;
	linearLambda = c.linear.lambda;
	return gRigidJointConstraintSize;
}

bool RnRigidBlockJoint::IsBlockSolved() const
{
	return true;
}

bool RnRigidBlockJoint::UseBlock() const
{
	return linearEnabled && !IsAngularSpring() && !IsLinearSpring();
}

int RnRigidBlockJoint::SaveVelocityConstraints( unsigned char* buffer )
{
	if ( !UseBlock() )
		return RnRigidJoint::SaveVelocityConstraints( buffer );

	RigidBlock c;
	std::memcpy( &c, buffer, sizeof c );
	angularLambda = c.angular;
	linearLambda = c.linear;
	return gRigidBlockJointConstraintSize;
}

void RnRigidJoint::ResetLambdas()
{
	angularLambda = linearLambda = {};
}

float RnRigidJoint::GetConstraintForce( float dt ) const
{
	return linearLambda.Length() / dt;
}

float RnRigidJoint::GetConstraintTorque( float dt ) const
{
	return angularLambda.Length() / dt;
}

int RnRigidJoint::SolveVelocityConstraints( unsigned char* buffer, RnVector3* velocities )
{
	RigidScalar c;
	std::memcpy( &c, buffer, sizeof c );

	RnVector3* a = velocities + 2*c.indexA;
	RnVector3* b = velocities + 2*c.indexB;
	RnVector3 angular = Solve( c.angular, b[1] - a[1] );
	a[1] = a[1] - c.angular.invInertiaA * angular;
	b[1] = b[1] + c.angular.invInertiaB * angular;
	RnSoftLinearConstraint3& l = c.linear;
	RnVector3 linear = Solve( l, RelativeVelocity( a, b, l.rA, l.rB ) );
	Apply( a, b, {}, linear, l.rA, l.rB, l.invMassA, l.invMassB, l.invInertiaA, l.invInertiaB );
	std::memcpy( buffer, &c, sizeof c );
	return gRigidJointConstraintSize;
}

int RnRigidBlockJoint::SolveVelocityConstraints( unsigned char* buffer, RnVector3* velocities )
{
	if ( !UseBlock() )
		return RnRigidJoint::SolveVelocityConstraints( buffer, velocities );

	RigidBlock c;
	std::memcpy( &c, buffer, sizeof c );

	RnVector3* a = velocities + 2*c.indexA;
	RnVector3* b = velocities + 2*c.indexB;
	const RigidImpulse push( c, b[1] - a[1], RelativeVelocity( a, b, c.rA, c.rB ) );
	RnVector3 angular = Accumulate( c.angular, push.angular, c.maxAngular, true );
	RnVector3 linear = Accumulate( c.linear, push.linear, c.maxLinear, true );
	Apply( a, b, angular, linear, c.rA, c.rB, c.invMassA, c.invMassB, c.inertiaA, c.inertiaB );
	std::memcpy( buffer, &c, sizeof c );
	return gRigidBlockJointConstraintSize;
}

bool RnRigidJoint::ProjectPositionConstraints()
{
	if ( !IsAngularSpring() )
	{
		const RnMat3 sum = CombinedInertia( bodies[0]->inverseInertia, bodies[1]->inverseInertia );
		RnVector3 torque = AngularMass( sum ) * AngularError( *this );
		bodies[0]->ApplyAngularPush( torque );
		bodies[1]->ApplyAngularPush( -torque );
	}

	if ( linearEnabled && !IsLinearSpring() )
	{
		const RigidAnchors p( *this );
		RnLinearConstraint3 row;
		rnCreateConstraint( row, bodies[0], p.rA, bodies[1], p.rB, {} );

		RnVector3 error = p.error;

		if ( error.LengthSquared() > 64 )
			error *= (8 / error.Length());

		RnVector3 push = row.mass * error;
		bodies[0]->ApplyLinearPushAt( push, p.rA );
		bodies[1]->ApplyLinearPushAt( -push, p.rB );
	}

	return true;
}

bool RnRigidBlockJoint::ProjectPositionConstraints()
{
	if ( !UseBlock() )
		return RnRigidJoint::ProjectPositionConstraints();

	RigidBlock c{};
	const RigidAnchors p( *this );
	BuildBlock( c, *this, p );
	const RigidImpulse push( c, AngularError( *this ), p.error );
	bodies[0]->ApplyLinearPush( -push.linear );
	bodies[0]->ApplyAngularPush( -(push.angular + p.rA.Cross( push.linear )) );
	bodies[1]->ApplyLinearPush( push.linear );
	bodies[1]->ApplyAngularPush( push.angular + p.rB.Cross( push.linear ) );
	return true;
}

bool RnRigidJoint::ShouldDisableContinuousCollisionDetection() const
{
	return enabled && linearEnabled && !IsLinearSpring()
	    && ( bodies[0]->type != RnBodyType::Dynamic || bodies[1]->type != RnBodyType::Dynamic );
}

int RnRigidJoint::LoadVelocityConstraints( unsigned char* buffer, RnVector3* velocities, int ia, int ib, float dt )
{
	RigidScalar c{};
	c.indexA = ia;
	c.indexB = ib;
	const RigidAnchors p( *this );
	const RnBody* a = bodies[0];
	const RnBody* b = bodies[1];

	if ( maxTorque > 0 )
	{
		RigidAngular& row = c.angular;
		row.invInertiaA = a->inverseInertia;
		row.invInertiaB = b->inverseInertia;
		row.lambda = angularLambda;
		row.maxLambda = maxTorque*dt;

		RnMat3 sum = CombinedInertia( row.invInertiaA, row.invInertiaB );
		if ( angularFrequency > 0 )
			Spring( row.bias, row.gamma, AngularMass( sum ), AngularError( *this ), angularFrequency, angularDampingRatio, dt );

		sum.elements[0] += row.gamma.x;
		sum.elements[4] += row.gamma.y;
		sum.elements[8] += row.gamma.z;
		row.mass = AngularMass( sum );
	}

	if ( !linearEnabled )
	{
		linearLambda = {};
	}
	else if ( maxForce > 0 )
	{
		RnVector3 bias{}, gamma{};

		if ( linearFrequency > 0 )
		{
			RnLinearConstraint3 row;
			rnCreateConstraint( row, a, p.rA, b, p.rB, {} );
			Spring( bias, gamma, row.mass, p.error, linearFrequency, linearDampingRatio, dt );
		}

		rnCreateConstraint( c.linear, a, p.rA, b, p.rB, bias, gamma, linearLambda, maxForce*dt );
	}

	WarmStart( *this, p, velocities, ia, ib );
	std::memcpy( buffer, &c, sizeof c );
	return gRigidJointConstraintSize;
}

int RnRigidBlockJoint::LoadVelocityConstraints( unsigned char* buffer, RnVector3* velocities, int ia, int ib, float dt )
{
	if ( !UseBlock() )
		return RnRigidJoint::LoadVelocityConstraints( buffer, velocities, ia, ib, dt );

	RigidBlock c{};
	c.indexA = ia;
	c.indexB = ib;
	const RigidAnchors p( *this );
	BuildBlock( c, *this, p );
	c.angular = angularLambda;
	c.linear = linearLambda;
	c.maxAngular = maxTorque*dt;
	c.maxLinear = maxForce*dt;
	WarmStart( *this, p, velocities, ia, ib );
	std::memcpy( buffer, &c, sizeof c );
	return gRigidBlockJointConstraintSize;
}

RnRigidJoint::RnRigidJoint( RnWorld* owner, RnBody* a, const RnTransform& frameA, RnBody* b, const RnTransform& frameB, bool collide )
	: RnJoint( owner, RnJointType::Rigid, a, frameA, b, frameB, collide )
{
}

void RnRigidJoint::WakeBodies()
{
	bodies[0]->WakeUp();
	bodies[1]->WakeUp();
}

void RnRigidJoint::SetParameter( float& field, float value, RnVector3* impulse )
{
	if ( field == value )
		return;

	WakeBodies();

	if ( impulse && value == 0 )
		*impulse = {};

	field = value;
}

void RnRigidJoint::SetRelativeTransform( const RnTransform& value )
{
	const RnVector3& p = relative.position;
	const RnQuaternion& q = relative.orientation;
	const RnVector3& v = value.position;
	const RnQuaternion& r = value.orientation;

	if ( p.x == v.x && p.y == v.y && p.z == v.z && q.x == r.x && q.y == r.y && q.z == r.z && q.w == r.w )
		return;

	WakeBodies();
	relative = value;
}

RnTransform RnRigidJoint::GetRelativeTransform() const
{
	return relative;
}

void RnRigidJoint::SetAngularFrequency( float value )
{
	SetParameter( angularFrequency, value, &angularLambda );
}

float RnRigidJoint::GetAngularFrequency() const
{
	return angularFrequency;
}

void RnRigidJoint::SetAngularDampingRatio( float value )
{
	SetParameter( angularDampingRatio, value );
}

float RnRigidJoint::GetAngularDampingRatio() const
{
	return angularDampingRatio;
}

void RnRigidJoint::SetMaxTorque( float value )
{
	SetParameter( maxTorque, value, &angularLambda );
}

float RnRigidJoint::GetMaxTorque() const
{
	return maxTorque;
}

bool RnRigidJoint::IsAngularSpring() const
{
	return angularFrequency > 0 || maxTorque != FLT_MAX;
}

void RnRigidJoint::SetLinearFrequency( float value )
{
	SetParameter( linearFrequency, value, &linearLambda );
}

float RnRigidJoint::GetLinearFrequency() const
{
	return linearFrequency;
}

void RnRigidJoint::SetLinearDampingRatio( float value )
{
	SetParameter( linearDampingRatio, value );
}

float RnRigidJoint::GetLinearDampingRatio() const
{
	return linearDampingRatio;
}

void RnRigidJoint::SetMaxForce( float value )
{
	SetParameter( maxForce, value, &linearLambda );
}

float RnRigidJoint::GetMaxForce() const
{
	return maxForce;
}

bool RnRigidJoint::IsLinearSpring() const
{
	return linearFrequency > 0 || maxForce != FLT_MAX;
}

RnRigidBlockJoint::RnRigidBlockJoint( RnWorld* owner, RnBody* a, const RnTransform& frameA, RnBody* b, const RnTransform& frameB, bool collide )
	: RnRigidJoint( owner, a, frameA, b, frameB, collide )
{
}

RnRigidJoint::~RnRigidJoint() = default;

RnRigidBlockJoint::~RnRigidBlockJoint() = default;
