//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#include "rubikon/joint.h"
#include "constraintsizes.h"
#include <atomic>
#include "rubikon/body.h"
#include "jointsolver.inl"
#include <algorithm>
#include <cmath>

static float Reciprocal( float k )
{
	return k*k <= RnGeometryMath::ZeroThreshold ? 0 : 1 / k;
}

// Each column is the relative anchor velocity produced by a unit impulse.
static RnMat3 LinearMass( const RnBody* a, RnVector3 rA, const RnBody* b, RnVector3 rB, RnVector3 gamma )
{
	float invMass = a->inverseMass + b->inverseMass;
	auto column = [&]( RnVector3 axis, float softness )
	{
		RnVector3 angularA = rA.Cross( axis ) * a->inverseInertia;
		RnVector3 angularB = rB.Cross( axis ) * b->inverseInertia;
		RnVector3 linear = axis * (invMass + softness);
		return linear + angularA.Cross( rA ) + angularB.Cross( rB );
	};
	RnVector3 x = column( { 1, 0, 0 }, gamma.x );
	RnVector3 y = column( { 0, 1, 0 }, gamma.y );
	RnVector3 z = column( { 0, 0, 1 }, gamma.z );

	RnVector3 row0 = y.Cross( z ), row1 = z.Cross( x ), row2 = x.Cross( y );
	float det = x.x * row0.x + y.x * row1.x + z.x * row2.x;

	if ( std::fabs( det ) <= RnGeometryMath::ZeroThreshold )
		return {};

	return { { row0.x/det, row1.x/det, row2.x/det,
			   row0.y/det, row1.y/det, row2.y/det,
			   row0.z/det, row1.z/det, row2.z/det } };
}

template <class C>
static void InitLinear( C& c, const RnBody* a, RnVector3 rA, const RnBody* b, RnVector3 rB, RnVector3 axis, float gamma, float lambda )
{
	c.rA = rA;
	c.rB = rB;
	c.axis = axis;
	c.lambda = lambda;
	c.invMassA = a->inverseMass;
	c.invMassB = b->inverseMass;
	RnVector3 jA = rA.Cross( axis ), jB = rB.Cross( axis );
	c.angularA = a->inverseInertia * jA;
	c.angularB = b->inverseInertia * jB;
	c.mass = Reciprocal( ( c.invMassA + c.invMassB ) + c.angularA.Dot( jA ) + c.angularB.Dot( jB ) + gamma );
}

template <class C>
static void InitAngular( C& c, const RnBody* a, const RnBody* b, RnVector3 axis, float gamma, float lambda )
{
	c.axis = axis;
	c.lambda = lambda;
	c.angularA = a->inverseInertia * axis;
	c.angularB = b->inverseInertia * axis;
	RnMat3 sum = RnJointSolver::CombinedInertia( a->inverseInertia, b->inverseInertia );
	c.mass = Reciprocal( axis.Dot( sum * axis ) + gamma );
}

template <class C>
static void SolveLinear( C& c, RnVector3& vA, RnVector3& wA, RnVector3& vB, RnVector3& wB, float gamma, float lower, float upper )
{
	RnVector3 relative = vB + wB.Cross( c.rB ) - (vA + wA.Cross( c.rA ));
	float old = c.lambda;
	float delta = ( relative.Dot( c.axis ) + c.bias + gamma * old ) * c.mass;
	// Match MINSS then MAXSS on ties, including signed zero.
	c.lambda = std::max( std::min( upper, old - delta ), lower );
	float impulse = c.lambda - old;
	vA -= c.axis * (c.invMassA * impulse);
	wA -= c.angularA * impulse;
	vB += c.axis * (c.invMassB * impulse);
	wB += c.angularB * impulse;
}

void rnCreateConstraint( RnSoftLinearConstraint1& c, const RnBody* a, const RnVector3& rA, const RnBody* b, const RnVector3& rB,
	const RnVector3& axis, float bias, float gamma, float lambda, float maxLambda )
{
	InitLinear( c, a, rA, b, rB, axis, gamma, lambda );
	c.bias = bias;
	c.gamma = gamma;
	c.maxLambda = maxLambda;
}

void rnCreateConstraint( RnSoftLinearConstraint3& c, const RnBody* a, const RnVector3& rA, const RnBody* b, const RnVector3& rB,
	const RnVector3& bias, const RnVector3& gamma, const RnVector3& lambda, float maxLambda )
{
	c = { rA, rB, bias, gamma, LinearMass( a, rA, b, rB, gamma ), lambda, maxLambda,
		  a->inverseMass, b->inverseMass, a->inverseInertia, b->inverseInertia };
}

void rnCreateConstraint( RnLinearLimitConstraint& c, const RnBody* a, const RnVector3& rA, const RnBody* b, const RnVector3& rB,
	float bias, const RnVector3& axis, float lambda, float lower, float upper )
{
	InitLinear( c, a, rA, b, rB, axis, 0, lambda );
	c.bias = bias;
	c.lower = lower;
	c.upper = upper;
}

void rnSolveConstraint( RnLinearLimitConstraint& c, RnVector3& vA, RnVector3& wA, RnVector3& vB, RnVector3& wB )
{
	SolveLinear( c, vA, wA, vB, wB, 0, c.lower, c.upper );
}

bool RnJoint::IsBlockSolved() const
{
	return false;
}

bool RnJoint::ShouldDisableContinuousCollisionDetection() const
{
	return false;
}

void RnJoint::ResetLambdas()
{
}

RnJoint::RnJoint( RnWorld* owner, RnJointType kind, RnBody* a, RnTransform const& frameA, RnBody* b, RnTransform const& frameB, bool collide )
	: world( owner )
	, type( kind )
	, bodies{ a, b }
	, frames{ frameA, frameB }
	, collideConnected( collide )
{
	edges[0] = { b, this, nullptr, nullptr };
	a->AddJoint( &edges[0] );
	edges[1] = { a, this, nullptr, nullptr };
	b->AddJoint( &edges[1] );
}

RnJoint::~RnJoint()
{
	bodies[1]->RemoveJoint( &edges[1] );
	bodies[0]->RemoveJoint( &edges[0] );
}

void RnJoint::EnableLinearConstraints()
{
	if ( linearEnabled == true )
		return;

	bodies[0]->WakeUp();
	bodies[1]->WakeUp();
	linearEnabled = true;
}

void RnJoint::DisableLinearConstraints()
{
	if ( linearEnabled == false )
		return;

	bodies[0]->WakeUp();
	bodies[1]->WakeUp();
	linearEnabled = false;
}

RnVector3 RnJoint::GetOrigin1() const
{
	return bodies[0]->transform.TransformPoint( frames[0].position );
}

RnQuaternion RnJoint::GetBasis1() const
{
	return bodies[0]->transform.orientation * frames[0].orientation;
}

RnTransform RnJoint::GetFrame1() const
{
	return { GetOrigin1(), GetBasis1() };
}

RnVector3 RnJoint::GetOrigin2() const
{
	return bodies[1]->transform.TransformPoint( frames[1].position );
}

RnQuaternion RnJoint::GetBasis2() const
{
	return bodies[1]->transform.orientation * frames[1].orientation;
}

RnTransform RnJoint::GetFrame2() const
{
	return { GetOrigin2(), GetBasis2() };
}

int RnJoint::GetMaxConstraintSize()
{
	static std::atomic<int> MaxConstraintSize{ 0 };
	int size = MaxConstraintSize.load( std::memory_order_relaxed );

	if ( !size )
	{
		size = std::max( { 0,
			gSphericalJointConstraintSize,
			gRevoluteJointConstraintSize,
			gRevoluteBlockJointConstraintSize,
			gPrismaticJointConstraintSize,
			gPrismaticBlockJointConstraintSize,
			gRigidJointConstraintSize,
			gRigidBlockJointConstraintSize,
			gDistanceJointConstraintSize,
			gPulleyJointConstraintSize,
			gVehicleJointConstraintSize,
			gWheelJointConstraintSize
		} );
		MaxConstraintSize.store( size, std::memory_order_relaxed );
	}

	return size;
}

void rnCreateConstraint( RnLinearConstraint1& c, const RnBody* a, const RnVector3& rA, const RnBody* b, const RnVector3& rB,
	const RnVector3& axis, float lambda )
{
	InitLinear( c, a, rA, b, rB, axis, 0, lambda );
}

void rnSolveConstraint( RnSoftLinearConstraint1& c, RnVector3& vA, RnVector3& wA, RnVector3& vB, RnVector3& wB )
{
	SolveLinear( c, vA, wA, vB, wB, c.gamma, -c.maxLambda, c.maxLambda );
}

void rnCreateConstraint( RnLinearConstraint3& c, const RnBody* a, const RnVector3& rA, const RnBody* b, const RnVector3& rB,
	const RnVector3& lambda )
{
	c = { rA, rB, LinearMass( a, rA, b, rB, {} ), lambda,
		  a->inverseMass, b->inverseMass, a->inverseInertia, b->inverseInertia };
}

void rnCreateConstraint( RnAngularConstraint1& c, const RnBody* a, const RnBody* b, const RnVector3& axis, float lambda )
{
	InitAngular( c, a, b, axis, 0, lambda );
}

void rnCreateConstraint( RnSoftAngularConstraint1& c, const RnBody* a, const RnBody* b, const RnVector3& axis,
	float bias, float gamma, float lambda, float maxLambda )
{
	InitAngular( c, a, b, axis, gamma, lambda );
	c.bias = bias;
	c.gamma = gamma;
	c.maxLambda = maxLambda;
}
