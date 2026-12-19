//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#pragma once

#include "rubikon/body.h"
#include "rubikon/joint.h"
#include "solver.inl"

namespace RnJointSolver
{
template<class Block, class AnchorPair>
inline void LoadBlockMass( Block& c, const RnJoint& j, const AnchorPair& p )
{
	c.rA = p.rA;
	c.rB = p.rB;
	c.invMassA = j.bodies[0]->inverseMass;
	c.invMassB = j.bodies[1]->inverseMass;
	c.inertiaA = j.bodies[0]->inverseInertia;
	c.inertiaB = j.bodies[1]->inverseInertia;
}

// localInertia stores the inverse tensor. Only its inverse's diagonal is needed.
inline float FrictionRadius( const RnMat3& localInertia, float inv )
{
	const float (&m)[9] = localInertia.elements;
	RnVector3 x{ m[0], m[1], m[2] }, y{ m[3], m[4], m[5] }, z{ m[6], m[7], m[8] };
	RnVector3 u = y.Cross( z );
	float det = u.Dot( x );
	float trace = 0;

	if ( inv > 0 && std::abs( det ) > RnGeometryMath::ZeroThreshold )
		trace = u.x/det + z.Cross( x ).y/det + x.Cross( y ).z/det;

	return std::sqrt( trace * inv / 3 );
}

struct RelativeRotation
{
	explicit RelativeRotation( const RnJoint& j )
		: a( j.GetBasis1() )
		, b( j.GetBasis2() )
	{
		// Choose the shortest representative of conjugate(A) * B.
		RnVector3 u{ a.x, a.y, a.z }, t{ b.x, b.y, b.z };
		w = u.Dot( t ) + a.w*b.w;
		v = t.Cross( u ) + t * a.w - u * b.w;

		if ( w < 0 )
		{
			w = -w;
			v = -v;
		}
	}

	float Angle() const
	{
		return 2 * std::atan2( v.z, w );
	}

	float SwingAngle() const
	{
		return 2 * std::atan2( std::sqrt( v.x*v.x + v.y*v.y ), std::sqrt( w*w + v.z*v.z ) );
	}

	RnVector3 SwingAxis() const
	{
		return a.Rotate( {0,0,1} ).Cross( b.Rotate( {0,0,1} ) ).Unit();
	}

	// The swing constraints are the X and Y components of the relative quaternion.
	RnVector3 SwingX() const
	{
		return a.Rotate( { w, v.z, -v.y } ) * 0.5f;
	}
	RnVector3 SwingY() const
	{
		return a.Rotate( { -v.z, w, v.x } ) * 0.5f;
	}

	RnVector3 Twist() const
	{
		RnVector3 za = a.Rotate( {0,0,1} ), zb = b.Rotate( {0,0,1} );
		float slope = std::sqrt( ( v.x*v.x + v.y*v.y ) / ( w*w + v.z*v.z ) );
		return za + za.Cross( zb ).Unit().Cross( za ) * slope;
	}

	float LimitAngle( RnLimit limit ) const
	{
		float angle = Angle() - ( limit.lower + limit.upper ) * 0.5f;

		if ( angle < -RnGeometryMath::Pi )
			angle += RnGeometryMath::TwoPi;
		else if ( angle > RnGeometryMath::Pi )
			angle -= RnGeometryMath::TwoPi;

		return angle;
	}

	RnQuaternion a, b;
	RnVector3 v;
	float w;
};

struct Anchors
{
	explicit Anchors( const RnJoint& j )
	{
		RnVector3 a = j.GetOrigin1(), b = j.GetOrigin2();
		rA = a - j.bodies[0]->worldMassCenter;
		rB = b - j.bodies[1]->worldMassCenter;
		delta = b - a;
	}

	RnVector3 rA, rB, delta;
};

template<class Row>
void SolveAngular( Row& row, RnVector3* a, RnVector3* b, float bias, float lower, float upper, float softness = 0 )
{
	float change = -row.mass * ( row.axis.Dot( b[1] - a[1] ) + bias + softness );
	float old = row.lambda;
	row.lambda = std::max( lower, std::min( old + change, upper ) );
	a[1] = a[1] - row.angularA * (row.lambda - old);
	b[1] = b[1] + row.angularB * (row.lambda - old);
}

inline void SolveLinear( RnLinearConstraint1& c, RnVector3* a, RnVector3* b )
{
	float change = -c.mass * c.axis.Dot( RnSolverMath::RelativeVelocity( a, b, c.rA, c.rB ) );
	c.lambda += change;
	a[0] = a[0] - c.axis * (c.invMassA*change);
	b[0] = b[0] + c.axis * (c.invMassB*change);
	a[1] = a[1] - c.angularA * change;
	b[1] = b[1] + c.angularB * change;
}

inline RnMat3 CombinedInertia( const RnMat3& a, const RnMat3& b )
{
	RnMat3 sum;

	for ( int i = 0; i < 9; ++i )
		sum.elements[i] = a.elements[i] + b.elements[i];

	return sum;
}

inline RnMat3 AngularMass( RnMat3 sum )
{
	// The scalar solver inverts the transpose. Rotation can leave the two
	// halves of the inertia tensor a few ulps apart on later iterations.
	const float (&m)[9] = sum.elements;
	RnVector3 x{ m[0],m[3],m[6] }, y{ m[1],m[4],m[7] }, z{ m[2],m[5],m[8] };
	RnVector3 u = y.Cross( z ), v = z.Cross( x ), w = x.Cross( y );
	float d = x.x*u.x + y.x*v.x + z.x*w.x;

	if ( std::abs( d ) <= RnGeometryMath::ZeroThreshold )
		return {};

	return { { u.x/d, v.x/d, w.x/d, u.y/d, v.y/d, w.y/d, u.z/d, v.z/d, w.z/d } };
}

inline void ProjectAngular( RnJoint& j, RnVector3 axis, float error )
{
	RnMat3 inertia = CombinedInertia( j.bodies[0]->inverseInertia, j.bodies[1]->inverseInertia );
	float k = (inertia * axis).Dot( axis );
	if ( k*k <= RnGeometryMath::ZeroThreshold )
		return;

	RnVector3 push = axis * (error / k);
	j.bodies[0]->ApplyAngularPush( push );
	j.bodies[1]->ApplyAngularPush( -push );
}
}
