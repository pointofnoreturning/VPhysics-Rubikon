//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#pragma once
#include "rubikon/contact.h"
#include "rubikon/body.h"
#include "rubikon/shape.h"
#include "rubikon/rnmath.inl"
#include "tier1/convar.h"

extern ConVar vrn_disable_restitution_with_joints;
extern ConVar vrn_soft_contact_mass_ratio;

namespace RnContactSolver
{
using Constraint = RnContactConstraint;
using Point = Constraint::Point;

inline float Skin( RnShape const* shape )
{
	return shape->type >= RnShapeType::Hull ? RnGeometryMath::HullRadius : 0;
}

inline bool SoftContact( const RnBody* a, const RnBody* b )
{
	float limit = vrn_soft_contact_mass_ratio.GetFloat();
	if ( limit < 0 )
		return false;

	if ( a->type == RnBodyType::Kinematic )
		return b->type == RnBodyType::Dynamic;

	if ( b->type == RnBodyType::Kinematic )
		return a->type == RnBodyType::Dynamic;

	if ( a->type != RnBodyType::Dynamic || b->type != RnBodyType::Dynamic )
		return false;

	float x = a->inverseMass > 0 ? 1/a->inverseMass : 0;
	float y = b->inverseMass > 0 ? 1/b->inverseMass : 0;
	return std::max(x,y) > limit * std::min(x,y);
}

inline void Apply( RnVector3* a, RnVector3* b, RnVector3 axis, float impulse, float ma, float mb, RnVector3 wa, RnVector3 wb )
{
	a[0] = a[0] - axis * impulse * ma;
	b[0] = b[0] + axis * impulse * mb;
	a[1] = a[1] - wa * impulse;
	b[1] = b[1] + wb * impulse;
}

inline void ApplyNormal( RnVector3* a, RnVector3* b, Point const& p, float impulse )
{
	Apply( a, b, p.normal, impulse, p.invMassA, p.invMassB, p.angularA, p.angularB );
}

inline float PreparePoint( Point& p, RnBody const* a, RnBody const* b, RnVector3 n, RnVector3 ra, RnVector3 rb )
{
	p.normal = n;
	p.offsetA = ra;
	p.offsetB = rb;
	p.invMassA = a->inverseMass;
	p.invMassB = b->inverseMass;
	RnVector3 ja = ra.Cross( n ), jb = rb.Cross( n );
	p.angularA = a->inverseInertia * ja;
	p.angularB = b->inverseInertia * jb;
	return p.invMassA + p.invMassB + ja.Dot( p.angularA ) + jb.Dot( p.angularB );
}
}
