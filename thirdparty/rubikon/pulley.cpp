//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#include "rubikon/pulley.h"
#include "constraintsizes.h"
#include "rubikon/body.h"
#include "rubikon/rnmath.inl"
#include <cstring>

struct PulleyConstraint
{
	void Apply( RnVector3* velocities, float impulse ) const
	{
		RnVector3* a = velocities + 2*indexA;
		RnVector3* b = velocities + 2*indexB;
		a[0] = a[0] + response[0] * impulse;
		a[1] = a[1] + response[1] * impulse;
		b[0] = b[0] + response[2] * impulse;
		b[1] = b[1] + response[3] * impulse;
	}

	int indexA, indexB;
	RnVector3 jacobian[4];  // Linear A, angular A, linear B, angular B
	RnVector3 response[4];  // Inverse mass times each Jacobian
	float bias, gamma, mass, lambda, lower, upper;
};

struct PulleySegment
{
	PulleySegment( const RnBody& body, RnVector3 point, RnVector3 ground )
	{
		offset = point - body.worldMassCenter;
		length = rnPulleyAxis( axis, point, ground );
		angular = offset.Cross( axis );
	}

	float InverseMass( const RnBody& body ) const
	{
		return body.inverseMass + angular.Dot( body.inverseInertia * angular );
	}

	RnVector3 offset, axis, angular;
	float length;
};

struct Pulley
{
	explicit Pulley( const RnPulleyJoint& j )
		: a( *j.bodies[0], j.GetOrigin1(), j.ground1 )
		, b( *j.bodies[1], j.GetOrigin2(), j.ground2 )
	{
	}

	float InverseMass( const RnPulleyJoint& j ) const
	{
		return a.InverseMass( *j.bodies[0] ) + j.ratio*j.ratio * b.InverseMass( *j.bodies[1] );
	}

	float Slack( const RnPulleyJoint& j ) const
	{
		return ( j.restLength1 + j.ratio*j.restLength2 ) - ( a.length + j.ratio*b.length );
	}

	PulleySegment a, b;
};

int gPulleyJointConstraintSize = rnConstraintStride<PulleyConstraint>();

float RnPulleyJoint::GetConstraintForce( float dt ) const
{
	return std::abs( lambda ) / dt;
}

int RnPulleyJoint::SolveVelocityConstraints( unsigned char* buffer, RnVector3* velocities )
{
	PulleyConstraint c;
	std::memcpy( &c, buffer, sizeof c );

	const RnVector3* a = velocities + 2*c.indexA;
	const RnVector3* b = velocities + 2*c.indexB;
	float speed = c.jacobian[0].Dot( a[0] ) + c.jacobian[1].Dot( a[1] )
	                  + c.jacobian[2].Dot( b[0] ) + c.jacobian[3].Dot( b[1] );

	float old = c.lambda;
	c.lambda = std::clamp( old - ( speed + c.bias + c.gamma*old ) * c.mass, c.lower, c.upper );
	c.Apply( velocities, c.lambda - old );
	std::memcpy( buffer, &c, sizeof c );
	return gPulleyJointConstraintSize;
}

int RnPulleyJoint::SaveVelocityConstraints( unsigned char* buffer )
{
	std::memcpy( &lambda, buffer + offsetof(PulleyConstraint, lambda), sizeof lambda );
	return gPulleyJointConstraintSize;
}

void RnPulleyJoint::ResetLambdas()
{
	lambda = 0;
}

float rnPulleyAxis( RnVector3& axis, const RnVector3& point, const RnVector3& ground )
{
	RnVector3 delta = point - ground;
	float length = delta.Length();
	axis = length <= 10 * RnGeometryMath::LinearSlop ? RnVector3{} : delta / length;
	return length;
}

bool RnPulleyJoint::ProjectPositionConstraints()
{
	if ( frequency > 0 )
		return true;

	const Pulley p( *this );
	float k = p.InverseMass( *this );

	if ( k*k > RnGeometryMath::ZeroThreshold )
	{
		float error = p.Slack( *this );

		if ( !rigid )
			error = std::min( ( error + RnGeometryMath::LinearSlop ) * 0.1f, 0.f );

		float push = std::clamp( error, -8.f, 8.f ) / k;
		bodies[0]->ApplyLinearPushAt( p.a.axis * push, p.a.offset );
		bodies[1]->ApplyLinearPushAt( p.b.axis * (ratio*push), p.b.offset );
	}

	return true;
}

float RnPulleyJoint::GetConstraintTorque( float dt ) const
{
	const Pulley p( *this );
	return std::max( std::abs( lambda ) * p.a.angular.Length(),
	                 std::abs( lambda*ratio ) * p.b.angular.Length() ) / dt;
}

int RnPulleyJoint::LoadVelocityConstraints( unsigned char* buffer, RnVector3* velocities, int ia, int ib, float dt )
{
	const Pulley p( *this );
	PulleyConstraint c{};
	c.indexA = ia;
	c.indexB = ib;
	c.jacobian[0] = -p.a.axis;
	c.jacobian[1] = -p.a.angular;
	c.jacobian[2] = p.b.axis * (-ratio);
	c.jacobian[3] = p.b.angular * (-ratio);

	for ( int i = 0; i < 2; ++i )
	{
		c.response[2*i] = c.jacobian[2*i] * bodies[i]->inverseMass;
		c.response[2*i+1] = bodies[i]->inverseInertia * c.jacobian[2*i+1];
	}

	float k = p.InverseMass( *this );
	c.mass = RnGeometryMath::ReciprocalOrZero( k );
	c.lambda = lambda;
	c.upper = maxForce > 0 ? maxForce*dt : FLT_MAX;
	c.lower = rigid ? -c.upper : 0;

	if ( !rigid )
	{
		float slack = p.Slack( *this );

		if ( frequency <= 0 )
		{
			c.bias = slack > 0 ? slack / dt : 0;
		}
		else if ( c.mass > 0 )
		{
			float omega = RnGeometryMath::TwoPi * frequency;
			float ks = omega*omega * c.mass * dt;
			float damping = 2*dampingRatio * omega * c.mass;
			c.gamma = 1 / ( ( damping + ks ) * dt );
			c.bias = ks * c.gamma * slack;
			c.mass = 1 / ( k + c.gamma );
		}
	}

	std::memcpy( buffer, &c, sizeof c );
	c.Apply( velocities, lambda );
	return gPulleyJointConstraintSize;
}

RnPulleyJoint::RnPulleyJoint( RnWorld* owner, RnBody* a, const RnTransform& frameA, const RnVector3& groundA,
                              RnBody* b, const RnTransform& frameB, const RnVector3& groundB, float scale, bool isRigid, bool collide )
	: RnJoint( owner, RnJointType::Pulley, a, frameA, b, frameB, collide )
	, ground1( groundA )
	, ground2( groundB )
	, restLength1( (GetOrigin1() - groundA).Length() )
	, restLength2( (GetOrigin2() - groundB).Length() )
	, ratio( scale )
	, rigid( isRigid )
{
}

void RnPulleyJoint::SetFrequency( float value )
{
	if ( frequency == value )
		return;

	frequency = value;
	bodies[0]->WakeUp();
	bodies[1]->WakeUp();
}

float RnPulleyJoint::GetFrequency() const
{
	return frequency;
}

void RnPulleyJoint::SetDampingRatio( float value )
{
	if ( dampingRatio == value )
		return;

	dampingRatio = value;
	bodies[0]->WakeUp();
	bodies[1]->WakeUp();
}

float RnPulleyJoint::GetDampingRatio() const
{
	return dampingRatio;
}

RnVector3 RnPulleyJoint::GetGround1() const
{
	return ground1;
}

RnVector3 RnPulleyJoint::GetGround2() const
{
	return ground2;
}

void RnPulleyJoint::SetGround1( const RnVector3& value )
{
	ground1 = value;
}

void RnPulleyJoint::SetGround2( const RnVector3& value )
{
	ground2 = value;
}

float RnPulleyJoint::GetRatio() const
{
	return ratio;
}

float RnPulleyJoint::GetMaxForce() const
{
	return maxForce;
}

void RnPulleyJoint::SetMaxForce( float value )
{
	maxForce = value;
}

bool RnPulleyJoint::IsRigid() const
{
	return rigid;
}

float RnPulleyJoint::GetRestLength1() const
{
	return restLength1;
}

float RnPulleyJoint::GetRestLength2() const
{
	return restLength2;
}

void RnPulleyJoint::SetRestLength1( float value )
{
	restLength1 = value;
}

void RnPulleyJoint::SetRestLength2( float value )
{
	restLength2 = value;
}

float RnPulleyJoint::GetLinearConstraintImpulse() const
{
	return lambda;
}

RnPulleyJoint::~RnPulleyJoint() = default;
