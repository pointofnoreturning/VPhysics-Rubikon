//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#include "rubikon/broadphase.h"
#include "rubikon/toi.h"
#include "rubikon/shape.h"
#include "rubikon/rnmath.inl"
#include <algorithm>
#include "rubikon/body.h"
#include "rubikon/contact.h"
#include "rubikon/world.h"
#include <cstring>

RnShape::RnShape( RnBody* owner, RnShapeType kind, RnMaterial const& mat, RnFilter const& mask )
	: body( owner )
	, type( kind )
	, material( mat )
	, filter( mask )
	, bounds{ { FLT_MAX, FLT_MAX, FLT_MAX }, { -FLT_MAX, -FLT_MAX, -FLT_MAX } }
{
}

RnShape::~RnShape()
{
}

bool RnShape::IsSensor() const
{
	return sensor;
}

void RnShape::SetSensor( bool enabled )
{
	if ( sensor == enabled )
		return;

	body->WakeUp();
	sensor = enabled;
}

void RnShape::SetMaterial( RnMaterial const& value )
{
	SetDensity( value.density );
	material.friction = value.friction;
	material.restitution = value.restitution;
}

float RnShape::GetDensity() const
{
	return material.density;
}

void RnShape::SetDensity( float value )
{
	if ( material.density == value )
		return;

	material.density = value;
	body->RebuildMass();
}

float RnShape::GetFriction() const
{
	return material.friction;
}

void RnShape::SetFriction( float value )
{
	material.friction = value;
}

float RnShape::GetRestitution() const
{
	return material.restitution;
}

void RnShape::SetRestitution( float value )
{
	material.restitution = value;
}

bool RnFilter::Allows( const RnFilter& other ) const
{
	unsigned int a[2], b[2];
	std::memcpy( a, data, sizeof a );
	std::memcpy( b, other.data, sizeof b );
	return ( a[1] & b[0] ) && ( a[0] & b[1] );
}

void RnShape::SetFilter( RnFilter const& value )
{
	if ( filter == value )
		return;

	RnWorld* world = body->world;

	for ( RnContactEdge* edge = body->contacts; edge; )
	{
		RnContact* contact = edge->contact;
		edge = edge->next;
		RnShape* const (&shapes)[2] = contact->shapes;

		if ( shapes[0] != this && shapes[1] != this )
			continue;

		RnShape* other = shapes[0] == this ? shapes[1] : shapes[0];

		if ( !value.Allows( other->filter ) )
			world->RemoveContact( contact, true );
	}

	world->broadphase->TouchProxy( proxy );
	filter = value;
}

void RnShape::Insert( RnBroadphase* phase, const RnTransform& pose )
{
	bounds = ComputeBounds( pose );

	if ( body->type != RnBodyType::Static )
	{
		RnVector3 margin{ 4, 4, 4 };
		bounds.mins -= margin;
		bounds.maxs += margin;
	}

	if ( phase )
		proxy = phase->CreateProxy( bounds, this );
}

void RnShape::Remove( RnBroadphase* phase )
{
	if ( phase && proxy.Valid() )
		phase->DestroyProxy( proxy );

	proxy = {};
	bounds = { { FLT_MAX, FLT_MAX, FLT_MAX }, { -FLT_MAX, -FLT_MAX, -FLT_MAX } };
}

float RnShape::ComputeFallbackTOI( RnSweep const& sweep ) const
{
	if ( type == RnShapeType::Mesh )
		return 1;

	RnQuaternion a = sweep.startRotation, b = sweep.endRotation;
	float cosine = std::abs( a.Dot( b ) );
	float angle = 2 * std::acos( std::min( cosine, 1.f ) );
	RnVector3 centroid = ComputeCentroid( { {}, {0,0,0,1} } );
	float travel = (sweep.endCenter - sweep.startCenter).Length()
	             + angle * (centroid - sweep.localCenter).Length();

	float limit = std::max( RnGeometryMath::LinearSlop, GetMinMotionRadius() );
	return limit > travel ? 1 : limit / travel;
}

RnBounds3 RnGeometry::ComputeBounds( const RnTransform& transform ) const
{
	RnVector3 lo{ FLT_MAX, FLT_MAX, FLT_MAX };
	RnVector3 hi = -lo;

	for ( int i = 0; i < count; ++i )
	{
		RnVector3 p = transform.TransformPoint( vertices[i] );
		lo = lo.Min( p );
		hi = hi.Max( p );
	}

	RnVector3 extent{ radius, radius, radius };
	return { lo - extent, hi + extent };
}
