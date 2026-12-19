//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#include "rubikon/distancejoint.h"
#include "constraintsizes.h"
#include "rubikon/body.h"
#include "rubikon/rnmath.inl"
#include <cstring>

struct DistanceConstraints
{
	int indexA, indexB;
	RnSoftLinearConstraint1 distance;
	RnLinearLimitConstraint lower, upper;
	RnSoftLinearConstraint3 damping;
};

struct DistanceAnchors
{
	explicit DistanceAnchors( const RnDistanceJoint& joint )
	{
		RnVector3 a = joint.GetOrigin1(), b = joint.GetOrigin2();
		rA = a - joint.bodies[0]->worldMassCenter;
		rB = b - joint.bodies[1]->worldMassCenter;
		RnVector3 delta = b - a;
		float squared = delta.LengthSquared();
		distance = std::sqrt( squared );
		axis = squared > RnGeometryMath::ZeroThreshold ? delta / distance : RnVector3{};
	}

	float InverseMass( const RnBody& a, const RnBody& b ) const
	{
		RnVector3 ja = rA.Cross( axis ), jb = rB.Cross( axis );
		return ( a.inverseMass + b.inverseMass ) + (a.inverseInertia * ja).Dot( ja )
		     + (b.inverseInertia * jb).Dot( jb );
	}

	RnVector3 rA, rB, axis;
	float distance;
};

static void ApplyImpulse( RnVector3* a, RnVector3* b, RnVector3 impulse, RnVector3 rA, RnVector3 rB, float invMassA, float invMassB,
                   const RnMat3& inertiaA, const RnMat3& inertiaB )
{
	a[0] = a[0] - impulse * invMassA;
	a[1] = a[1] - inertiaA * rA.Cross( impulse );
	b[0] = b[0] + impulse * invMassB;
	b[1] = b[1] + inertiaB * rB.Cross( impulse );
}

static void SolveDamping( RnSoftLinearConstraint3& c, RnVector3* a, RnVector3* b )
{
	RnVector3 relative = b[0] + b[1].Cross( c.rB ) - (a[0] + a[1].Cross( c.rA ));
	RnVector3 old = c.lambda;
	RnVector3 soft{ c.gamma.x * old.x, c.gamma.y * old.y, c.gamma.z * old.z };
	c.lambda = old - c.mass * (relative + c.bias + soft);
	float magnitude = c.lambda.Length();

	if ( magnitude > c.maxLambda )
		c.lambda *= (c.maxLambda / magnitude);

	ApplyImpulse( a, b, c.lambda - old, c.rA, c.rB, c.invMassA, c.invMassB, c.invInertiaA, c.invInertiaB );
}

int gDistanceJointConstraintSize = rnConstraintStride<DistanceConstraints>();

float RnDistanceJoint::GetConstraintForce( float dt ) const
{
	float total = lambda + lowerLambda + upperLambda;
	return ( total < 0 ? -total : total ) / dt;
}

int RnDistanceJoint::SaveVelocityConstraints( unsigned char* buffer )
{
	DistanceConstraints c;
	std::memcpy( &c, buffer, sizeof c );
	lambda = c.distance.lambda;
	lowerLambda = c.lower.lambda;
	upperLambda = c.upper.lambda;
	dampingLambda = c.damping.lambda;
	return gDistanceJointConstraintSize;
}

void RnDistanceJoint::ResetLambdas()
{
	lambda = lowerLambda = upperLambda = 0;
	dampingLambda = {};
}

float RnDistanceJoint::GetConstraintTorque( float dt ) const
{
	const DistanceAnchors p( *this );
	RnVector3 impulse = p.axis * (lambda + lowerLambda + upperLambda) + dampingLambda;
	return std::max( p.rA.Cross( impulse ).Length(), p.rB.Cross( impulse ).Length() ) / dt;
}

bool RnDistanceJoint::ProjectPositionConstraints()
{
	if ( springEnabled && !limitEnabled )
		return true;

	const DistanceAnchors p( *this );
	float error = p.distance - length;

	if ( springEnabled )
	{
		constexpr float slop = RnGeometryMath::LinearSlop;

		if ( p.distance < limit.lower )
			error = std::min( p.distance - limit.lower + slop, 0.0f );
		else if ( p.distance > limit.upper )
			error = std::max( p.distance - limit.upper - slop, 0.0f );
		else
			return true;
	}

	error = std::clamp( error, -8.0f, 8.0f );

	if ( error != 0 )
	{
		float k = p.InverseMass( *bodies[0], *bodies[1] );

		if ( k*k > RnGeometryMath::ZeroThreshold )
		{
			RnVector3 push = p.axis * (-error / k);
			bodies[0]->ApplyLinearPushAt( -push, p.rA );
			bodies[1]->ApplyLinearPushAt( push, p.rB );
		}
	}

	return true;
}

int RnDistanceJoint::LoadVelocityConstraints( unsigned char* buffer, RnVector3* velocities, int indexA, int indexB, float dt )
{
	DistanceConstraints c{};
	c.indexA = indexA;
	c.indexB = indexB;
	const RnBody* a = bodies[0];
	const RnBody* b = bodies[1];
	const DistanceAnchors p( *this );
	float extension = p.distance - length;
	auto create = [&]( float bias, float gamma ) {
		rnCreateConstraint( c.distance, a, p.rA, b, p.rB, p.axis, bias, gamma, lambda, FLT_MAX );
	};

	if ( !springEnabled )
	{
		create( 0, 0 );
	}
	else
	{
		bool slack = onlyStretch && extension <= 0;

		if ( slack )
		{
			lambda = 0;
		}
		else if ( absolute )
		{
			float ks = stiffness * dt;
			float denominator = ( damping + ks ) * dt;

			if ( denominator > 0 )
			{
				float gamma = 1 / denominator;
				create( ks * gamma * extension, gamma );
			}
			else
			{
				lambda = 0;
			}
		}
		else if ( frequency > 0 )
		{
			float k = p.InverseMass( *a, *b );
			float mass = k*k <= RnGeometryMath::ZeroThreshold ? 0 : 1 / k;
			float omega = RnGeometryMath::TwoPi * frequency;
			float ks = omega * omega * mass * dt;
			float gamma = 1 / ( ( 2 * dampingRatio * omega * mass + ks ) * dt );
			create( ks * gamma * extension, gamma );
		}

		if ( !slack && relativeDamping > 0 )
		{
			float g = 1 / ( relativeDamping * dt );
			rnCreateConstraint( c.damping, a, p.rA, b, p.rB, {}, { g, g, g }, dampingLambda, FLT_MAX );
		}
		else
		{
			dampingLambda = {};
		}

		if ( limitEnabled )
		{
			float lowerBias = std::max( p.distance - limit.lower, 0.0f ) / dt;
			float upperBias = std::min( p.distance - limit.upper, 0.0f ) / dt;
			rnCreateConstraint( c.lower, a, p.rA, b, p.rB, lowerBias, p.axis, lowerLambda, 0, FLT_MAX );
			rnCreateConstraint( c.upper, a, p.rA, b, p.rB, upperBias, p.axis, upperLambda, -FLT_MAX, 0 );
		}
	}

	std::memcpy( buffer, &c, sizeof c );

	RnVector3 impulse = p.axis * (lambda + lowerLambda + upperLambda) + dampingLambda;
	ApplyImpulse( velocities + 2*indexA, velocities + 2*indexB, impulse, p.rA, p.rB,
	              a->inverseMass, b->inverseMass, a->inverseInertia, b->inverseInertia );
	return gDistanceJointConstraintSize;
}

int RnDistanceJoint::SolveVelocityConstraints( unsigned char* buffer, RnVector3* velocities )
{
	DistanceConstraints c;
	std::memcpy( &c, buffer, sizeof c );

	RnVector3* a = velocities + 2*c.indexA;
	RnVector3* b = velocities + 2*c.indexB;
	rnSolveConstraint( c.distance, a[0], a[1], b[0], b[1] );
	rnSolveConstraint( c.lower, a[0], a[1], b[0], b[1] );
	rnSolveConstraint( c.upper, a[0], a[1], b[0], b[1] );
	SolveDamping( c.damping, a, b );
	std::memcpy( buffer, &c, sizeof c );
	return gDistanceJointConstraintSize;
}

RnDistanceJoint::RnDistanceJoint( RnWorld* owner, RnBody* a, const RnTransform& frameA, RnBody* b, const RnTransform& frameB, bool collide )
	: RnJoint( owner, RnJointType::Distance, a, frameA, b, frameB, collide )
	, length( (GetOrigin2() - GetOrigin1()).Length() )
{
}

void RnDistanceJoint::WakeBodies()
{
	bodies[0]->WakeUp();
	bodies[1]->WakeUp();
}

void RnDistanceJoint::SetLength( float value )
{
	if ( length == value )
		return;

	WakeBodies();
	lambda = 0;
	length = value;
}

float RnDistanceJoint::GetLength() const
{
	return length;
}

void RnDistanceJoint::EnableSpring()
{
	if ( springEnabled )
		return;

	WakeBodies();
	springEnabled = true;
	RnDistanceJoint::ResetLambdas();
}

void RnDistanceJoint::DisableSpring()
{
	if ( !springEnabled )
		return;

	WakeBodies();
	springEnabled = false;
	RnDistanceJoint::ResetLambdas();
}

bool RnDistanceJoint::IsSpringEnabled() const
{
	return springEnabled;
}

void RnDistanceJoint::SetSpringFrequency( float value )
{
	if ( frequency == value && !absolute )
		return;

	absolute = false;
	WakeBodies();

	if ( value == 0 )
		lambda = 0;

	frequency = value;
}

float RnDistanceJoint::GetSpringFrequency() const
{
	return frequency;
}

void RnDistanceJoint::SetSpringDampingRatio( float value )
{
	if ( dampingRatio == value && !absolute )
		return;

	absolute = false;
	WakeBodies();
	dampingRatio = value;
}

float RnDistanceJoint::GetSpringDampingRatio() const
{
	return dampingRatio;
}

void RnDistanceJoint::SetSpringStiffnessAndDamping( float k, float d )
{
	if ( absolute && stiffness == k && damping == d )
		return;

	WakeBodies();

	if ( k == 0 && d == 0 )
		lambda = 0;

	absolute = true;
	stiffness = k;
	damping = d;
}

bool RnDistanceJoint::IsSpringAbsolute() const
{
	return absolute;
}

float RnDistanceJoint::GetSpringStiffness() const
{
	return stiffness;
}

float RnDistanceJoint::GetSpringDamping() const
{
	return damping;
}

void RnDistanceJoint::SetSpringOnlyStretch( bool value )
{
	if ( onlyStretch == value )
		return;

	WakeBodies();
	onlyStretch = value;
}

bool RnDistanceJoint::IsSpringOnlyStretch() const
{
	return onlyStretch;
}

void RnDistanceJoint::SetRelativeDamping( float value )
{
	if ( relativeDamping == value )
		return;

	WakeBodies();

	if ( value == 0 )
		dampingLambda = {};

	relativeDamping = value;
}

float RnDistanceJoint::GetRelativeDamping() const
{
	return relativeDamping;
}

void RnDistanceJoint::EnableSpringLimit()
{
	if ( limitEnabled )
		return;

	WakeBodies();
	limitEnabled = true;
	lowerLambda = upperLambda = 0;
}

void RnDistanceJoint::DisableSpringLimit()
{
	if ( !limitEnabled )
		return;

	WakeBodies();
	limitEnabled = false;
	lowerLambda = upperLambda = 0;
}

bool RnDistanceJoint::IsSpringLimitEnabled() const
{
	return limitEnabled;
}

void RnDistanceJoint::SetSpringLimit( const RnLimit& value )
{
	if ( limit.lower == value.lower && limit.upper == value.upper )
		return;

	WakeBodies();
	lowerLambda = upperLambda = 0;
	limit = value;
}

RnLimit RnDistanceJoint::GetSpringLimit() const
{
	return limit;
}

float RnDistanceJoint::GetLimitForce( float dt ) const
{
	float total = lowerLambda + upperLambda;
	return ( total < 0 ? -total : total ) / dt;
}

RnDistanceJoint::~RnDistanceJoint() = default;
