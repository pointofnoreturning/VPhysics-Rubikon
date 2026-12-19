//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#include "contactsolver.inl"
#include "constraintsizes.h"
#include "solver.inl"
#include "rubikon/contact.h"
#include "rubikon/wheelcontact.h"
#include "rubikon/body.h"
#include "rubikon/shape.h"
#include "rubikon/rnmath.inl"
#include "rubikon/toi.h"
#include <algorithm>
#include <atomic>
#include <new>

// Combine both tangent impulses before updating velocity, including on warm starts.
static void ApplyFriction( RnContactSolver::Constraint const& c, RnVector3* a, RnVector3* b, float x, float y )
{
	RnVector3 impulse = c.tangents[0] * x + c.tangents[1] * y;
	a[0] = a[0] - impulse * c.invMassA;
	b[0] = b[0] + impulse * c.invMassB;
	a[1] = a[1] - (c.tangentA[0] * x + c.tangentA[1] * y);
	b[1] = b[1] + (c.tangentB[0] * x + c.tangentB[1] * y);
}

static void ApplyTwist( RnContactSolver::Constraint const& c, RnVector3* a, RnVector3* b, float impulse )
{
	a[1] = a[1] - c.twistA * impulse;
	b[1] = b[1] + c.twistB * impulse;
}

static void PrepareFriction( RnContactSolver::Constraint& c, RnBody const* a, RnBody const* b, RnManifold const& m, bool warm )
{
	c.normal = m.normal;
	c.twistA = a->inverseInertia * m.normal;
	c.twistB = b->inverseInertia * m.normal;
	RnMat3 inertia;
	for ( int i = 0; i < 9; ++i )
		inertia.elements[i] = a->inverseInertia.elements[i] + b->inverseInertia.elements[i];
	c.twistMass = RnGeometryMath::ReciprocalOrZero( m.normal.Dot( inertia * m.normal ) );
	c.twistImpulse = warm ? m.twistImpulse : 0;
	c.invMassA = a->inverseMass;
	c.invMassB = b->inverseMass;
	RnVector3 ja[2], jb[2];

	for ( int i = 0; i < 2; ++i )
	{
		c.tangents[i] = m.tangents[i];
		c.tangentImpulses[i] = warm ? m.tangentImpulses[i] : 0;
		ja[i] = c.offsetA.Cross( c.tangents[i] );
		jb[i] = c.offsetB.Cross( c.tangents[i] );
		c.tangentA[i] = a->inverseInertia * ja[i];
		c.tangentB[i] = b->inverseInertia * jb[i];
	}

	auto response = [&]( int i, int j ) {
		return ( i == j ? c.invMassA + c.invMassB : 0.f )
		     + ja[i].Dot( c.tangentA[j] ) + jb[i].Dot( c.tangentB[j] );
	};
	float x = response(0,0), y = response(0,1), z = response(1,1);
	float det = x*z - y*y;
	if ( !(std::abs( det ) > RnGeometryMath::ZeroThreshold) )
		return;
	c.tangentMass[0][0] = z / det;
	c.tangentMass[0][1] = c.tangentMass[1][0] = -y / det;
	c.tangentMass[1][1] = x / det;
}

int gContactConstraintSize = rnConstraintStride<RnContactConstraint>();

int RnContact::SaveVelocityConstraints( unsigned char* buffer )
{
	int bytes = 0;

	for ( RnManifold* m = manifolds.first; m != manifolds.last; ++m )
	{
		if ( !m->pointCount )
			continue;

		RnContactSolver::Constraint& c = *reinterpret_cast<RnContactSolver::Constraint*>( buffer + bytes );

		for ( int i = 0; i < c.pointCount; ++i )
			m->points[i].normalImpulse = c.points[i].impulse;

		m->twistImpulse = c.twistImpulse;
		std::copy_n( c.tangentImpulses, 2, m->tangentImpulses );
		bytes += gContactConstraintSize;
	}

	return bytes;
}

int RnContact::SolveVelocityConstraints( unsigned char* buffer, RnVector3* velocities )
{
	int bytes = 0;

	for ( RnManifold* m = manifolds.first; m != manifolds.last; ++m )
	{
		if ( !m->pointCount )
			continue;

		RnContactSolver::Constraint& c = *reinterpret_cast<RnContactSolver::Constraint*>( buffer + bytes );
		RnVector3* a = velocities + 2*c.indexA;
		RnVector3* b = velocities + 2*c.indexB;
		float twist = c.twistImpulse - c.twistMass * (b[1] - a[1]).Dot( c.normal );
		twist = std::clamp( twist, -c.twistLimit, c.twistLimit );
		ApplyTwist( c, a, b, twist - c.twistImpulse );
		c.twistImpulse = twist;

		// Friction subtracts the two A terms separately, unlike the normal rows.
		RnVector3 dv = b[0] + b[1].Cross( c.offsetB ) - a[0] - a[1].Cross( c.offsetA );
		float x = dv.Dot( c.tangents[0] ), y = dv.Dot( c.tangents[1] );
		float t[2];

		for ( int i = 0; i < 2; ++i )
			t[i] = c.tangentImpulses[i] - ( c.tangentMass[i][0]*x + c.tangentMass[i][1]*y );

		float squared = t[0]*t[0] + t[1]*t[1];

		if ( squared > c.tangentLimit*c.tangentLimit )
		{
			float scale = c.tangentLimit / std::sqrt( squared );

			for ( float& impulse : t )
				impulse *= scale;
		}

		ApplyFriction( c, a, b, t[0] - c.tangentImpulses[0], t[1] - c.tangentImpulses[1] );
		std::copy_n( t, 2, c.tangentImpulses );

		float force = 0, torque = 0;

		for ( int i = 0; i < c.pointCount; ++i )
		{
			RnContactSolver::Point& p = c.points[i];
			float speed = RnSolverMath::RelativeVelocity( a, b, p.offsetA, p.offsetB ).Dot( p.normal );
			float change = p.mass * ( speed + p.bias + p.softness*p.impulse );
			float next = std::max( 0.f, p.impulse - change );
			RnContactSolver::ApplyNormal( a, b, p, next - p.impulse );
			p.impulse = next;
			force += next;
			torque += next * c.twistRadius[i];
		}

		c.tangentLimit = c.friction * force;
		c.twistLimit = c.friction * torque;
		bytes += gContactConstraintSize;
	}

	return bytes;
}

RnContact::RnContact( RnWorld* owner, RnContactType kind, RnShape* a, RnShape* b )
	: world( owner )
	, type( kind )
	, shapes{ a, b }
	, bodies{ a->body, b->body }
{
	edges[0] = { bodies[1], this, nullptr, nullptr };
	bodies[0]->AddContact( &edges[0] );
	edges[1] = { bodies[0], this, nullptr, nullptr };
	bodies[1]->AddContact( &edges[1] );
}

void RnContact::SetTOIPose( RnBody const* body, RnTransform const& pose )
{
	toiBody = body;
	toiPose = pose;
}

void RnContact::ClearTOIPose()
{
	toiBody = nullptr;
}

RnTransform RnContact::GetBodyTransform( RnBody const* body ) const
{
	return body == toiBody ? toiPose : body->transform;
}

RnVector3 RnContact::GetBodyMassCenter( RnBody const* body ) const
{
	return body == toiBody
		? toiPose.TransformPoint( body->localMassCenter )
		: body->worldMassCenter;
}

int RnContact::LoadVelocityConstraints( unsigned char* buffer, RnVector3* velocities, int indexA, int indexB,
                                        float dt, bool warm )
{
	RnBody* a = bodies[0];
	RnBody* b = bodies[1];
	RnTransform ta = GetBodyTransform( a ), tb = GetBodyTransform( b );
	RnVector3 ca = GetBodyMassCenter( a ), cb = GetBodyMassCenter( b );
	RnVector3* va = velocities + 2*indexA;
	RnVector3* vb = velocities + 2*indexB;
	RnMaterial& ma = shapes[0]->material;
	RnMaterial& mb = shapes[1]->material;
	float restitution = std::sqrt( std::clamp( ma.restitution*mb.restitution, 0.f, 1.f ) );

	if ( restitution > 0 && vrn_disable_restitution_with_joints.GetBool() &&
	     ( a->HasLinearJointToDynamicBody() || b->HasLinearJointToDynamicBody() ) )
		restitution = 0;
	bool soft = RnContactSolver::SoftContact( a, b ) && dt > 0;
	float omega = soft ? RnGeometryMath::TwoPi * std::min( 15.f, 0.5f/dt ) : 0;
	int bytes = 0;

	for ( RnManifold* m = manifolds.first; m != manifolds.last; ++m )
	{
		if ( !m->pointCount )
			continue;

		RnContactSolver::Constraint& c = *new (buffer + bytes) RnContactSolver::Constraint{};
		c.indexA = indexA;
		c.indexB = indexB;
		c.friction = std::clamp( ma.friction*mb.friction, 0.f, 1.f );
		c.pointCount = m->pointCount;
		c.offsetA = m->worldPoint - ca;
		c.offsetB = m->worldPoint - cb;
		float force = 0, torque = 0;

		for ( int i = 0; i < c.pointCount; ++i )
		{
			RnContactSolver::Point& p = c.points[i];
			RnManifoldPoint& point = m->points[i];
			RnVector3 pa = ta.TransformPoint( point.localPointA );
			RnVector3 pb = tb.TransformPoint( point.localPointB );
			float k = RnContactSolver::PreparePoint( p, a, b, m->normal, pa - ca, pb - cb );

			if ( soft && k > 0 )
			{
				float mass = RnGeometryMath::ReciprocalOrZero( k );
				float spring = omega*omega * mass * dt;
				p.softness = 1 / ( dt * ( mass*(20*omega) + spring ) );
				float gap = (pb - pa).Dot( p.normal ) - RnContactSolver::Skin( shapes[0] ) - RnContactSolver::Skin( shapes[1] );
				p.bias = spring * p.softness * std::min( 0.f, gap + RnGeometryMath::LinearSlop );
			}

			p.mass = RnGeometryMath::ReciprocalOrZero( k + p.softness );
			RnVector3 dv = b->linearVelocity + b->angularVelocity.Cross( p.offsetB ) - a->linearVelocity - a->angularVelocity.Cross( p.offsetA );

			float speed = dv.Dot( p.normal );

			if ( speed < -40 )
				p.bias += speed * restitution;

			p.impulse = warm ? point.normalImpulse : 0;

			if ( warm )
				RnContactSolver::ApplyNormal( va, vb, p, p.impulse );

			c.twistRadius[i] = (pa - m->worldPoint).Length();
			force += point.normalImpulse;
			torque += point.normalImpulse * c.twistRadius[i];
		}

		c.tangentLimit = force*c.friction;
		c.twistLimit = torque*c.friction;
		PrepareFriction( c, a, b, *m, warm );

		if ( warm )
		{
			ApplyFriction( c, va, vb, c.tangentImpulses[0], c.tangentImpulses[1] );
			ApplyTwist( c, va, vb, c.twistImpulse );
		}

		bytes += gContactConstraintSize;
	}

	return bytes;
}

bool RnContact::ProjectPositionConstraints( float factor )
{
	RnBody* a = bodies[0];
	RnBody* b = bodies[1];

	if ( RnContactSolver::SoftContact( a, b ) )
		return true;

	float worst = 0;

	for ( RnManifold* m = manifolds.first; m != manifolds.last; ++m )
	{
		if ( type == RnContactType::Wheel &&
		     static_cast<const RnWheelContact*>( this )->IsManifoldCulled( int( m - manifolds.first ) ) )
			continue;

		for ( int i = 0; i < m->pointCount; ++i )
		{
			RnManifoldPoint& point = m->points[i];
			RnVector3 pa = GetBodyTransform( a ).TransformPoint( point.localPointA );
			RnVector3 pb = GetBodyTransform( b ).TransformPoint( point.localPointB );
			float separation = (pb - pa).Dot( m->normal ) - RnContactSolver::Skin( shapes[0] ) - RnContactSolver::Skin( shapes[1] );
			worst = std::min( worst, separation );
			float error = std::clamp( factor*(separation + RnGeometryMath::LinearSlop), -8.f, 0.f );

			if ( error < 0 )
			{
				RnContactSolver::Point p;
				float k = RnContactSolver::PreparePoint( p, a, b, m->normal, pa - GetBodyMassCenter(a), pb - GetBodyMassCenter(b) );

				if ( !(k*k > RnGeometryMath::ZeroThreshold) )
					continue;

				RnVector3 push = m->normal * (-error / k);
				a->ApplyLinearPushAt( -push, p.offsetA );
				b->ApplyLinearPushAt( push, p.offsetB );
			}
		}
	}

	return worst > -1.5f * RnGeometryMath::LinearSlop;
}

RnContact::~RnContact()
{
	bodies[0]->RemoveContact( &edges[0] );
	bodies[1]->RemoveContact( &edges[1] );
}

bool RnContact::IsTouching() const
{
	for ( RnManifold* m = manifolds.first; m != manifolds.last; ++m )
		if ( m->pointCount != 0 )
			return true;

	return false;
}

int RnContact::GetMaxConstraintSize()
{
	static std::atomic<int> MaxConstraintSize{ 0 };
	int size = MaxConstraintSize.load( std::memory_order_relaxed );

	if ( !size )
	{
		size = std::max( { 0,
			gContactConstraintSize,
			gWheelContactConstraintSize
		} );
		MaxConstraintSize.store( size, std::memory_order_relaxed );
	}

	return size;
}

float RnContact::ComputeSafeTOI( RnTOIQuery const& query, RnSweep const& a, RnSweep const& b ) const
{
	if ( query.state == RnTOIQuery::Overlapped || query.state == RnTOIQuery::Touching )
		return query.time;

	if ( query.state == RnTOIQuery::Separated )
		return 1;

	return std::min( shapes[0]->ComputeFallbackTOI( a ), shapes[1]->ComputeFallbackTOI( b ) );
}
