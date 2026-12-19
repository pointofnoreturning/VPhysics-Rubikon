//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#include "rubikon/vehiclebodies.h"
#include "rubikon/wheeljoint.h"
#include "rubikon/world.h"
#include "rubikon/broadphase.h"
#include "rubikon/sphereshape.h"
#include "capsuleshape.h"
#include "rubikon/gjk.h"
#include "rubikon/vehicle.h"
#include "rubikon/body.h"
#include "rubikon/rnmath.inl"
#include <algorithm>
#include <cfloat>
#include <cmath>
#include <cstring>

float rnComputeHalfExtent( RnBody const* body, RnVector3 const& direction )
{
	float lo = FLT_MAX, hi = -FLT_MAX;

	for ( RnListNode<RnShape>* node = body->shapes.next; node != &body->shapes; node = node->next )
	{
		RnShape* shape = static_cast<RnShape*>(node);
		if ( shape->type == RnShapeType::Mesh )
			continue;

		float radius = 0;

		if ( shape->type == RnShapeType::Sphere )
			radius = static_cast<RnSphereShape*>(shape)->GetSphere().radius;

		if ( shape->type == RnShapeType::Capsule )
			radius = static_cast<RnCapsuleShape*>(shape)->GetCapsule().radius;

		RnGJKProxy proxy = shape->GetGJKProxy();

		for ( int i = 0; i < proxy.count; ++i )
		{
			float d = proxy.vertices[i].Dot( direction );
			lo = std::min( lo, d - radius );
			hi = std::max( hi, d + radius );
		}
	}

	return hi < lo ? 0 : (hi-lo)*0.5f;
}

RnBody* RnVehicleBodies::GetChassisBody() const
{
	return chassis;
}

RnBody* RnVehicleBodies::GetWheelBody( int i ) const
{
	return wheels[i].body;
}

RnWheelJoint* RnVehicleBodies::GetWheelJoint( int i ) const
{
	return wheels[i].joint;
}

int RnVehicleBodies::FindWheelBody( RnBody const* body ) const
{
	for ( int i = 0; i < GetWheelCount(); ++i )
		if ( GetWheelBody(i) == body )
			return i;

	return -1;
}

int RnVehicleBodies::GetWheelCount() const
{
	return int(wheels.size());
}

RnVector3 RnVehicleBodies::GetLocalChassisForward() const
{
	return axes == 1
		? RnVector3{0,0,1}
		: axes == 2 ? RnVector3{0,-1,0}
		: axes == 3 ? RnVector3{0,1,0}
		: RnVector3{1,0,0};
}

RnVector3 RnVehicleBodies::GetLocalChassisLeft() const
{
	return GetLocalChassisUp().Cross( GetLocalChassisForward() );
}

RnVector3 RnVehicleBodies::GetLocalChassisUp() const
{
	return axes == 1 ? RnVector3{0,1,0} : RnVector3{0,0,1};
}

RnVector3 RnVehicleBodies::GetChassisForward() const
{
	return chassis->transform.orientation.Rotate( GetLocalChassisForward() );
}

RnVector3 RnVehicleBodies::GetChassisLeft() const
{
	return chassis->transform.orientation.Rotate( GetLocalChassisLeft() );
}

RnVector3 RnVehicleBodies::GetChassisUp() const
{
	return chassis->transform.orientation.Rotate( axes == 1 ? RnVector3{0,1,0} : RnVector3{0,0,1} );
}

float RnVehicleBodies::GetChassisPitch() const
{
	RnVector3 f = GetChassisForward();
	float horizontal = std::sqrt( f.x*f.x + f.y*f.y );
	return std::atan2( -f.z, horizontal );
}

float RnVehicleBodies::GetChassisYaw() const
{
	RnVector3 f = GetChassisForward();
	float horizontal = std::sqrt( f.x*f.x + f.y*f.y );
	if ( horizontal > 0.001f )
		return std::atan2( f.y, f.x );

	RnVector3 left = GetChassisLeft();
	return std::atan2( -left.x, left.y );
}

float RnVehicleBodies::GetChassisRoll() const
{
	RnVector3 f = GetChassisForward();
	float horizontal = std::sqrt( f.x*f.x + f.y*f.y );
	return horizontal > 0.001f ? std::atan2( GetChassisLeft().z, GetChassisUp().z ) : 0;
}

float RnVehicleBodies::GetChassisWeight() const
{
	return chassis->inverseMass > 0
		? (1 / chassis->inverseMass) * chassis->gravityScale * chassis->world->gravity.Length()
		: 0;
}

RnVector3 RnVehicleBodies::GetWheelCenter( int i ) const
{
	return wheels[i].body->worldMassCenter;
}

RnQuaternion RnVehicleBodies::GetWheelPlaneOrientation( int i ) const
{
	RnQuaternion a = wheels[i].body->transform.orientation, b = wheels[i].localPlane;
	RnVector3 u{ a.x, a.y, a.z }, v{ b.x, b.y, b.z };
	RnVector3 xyz = u * b.w + (v * a.w + u.Cross( v ));
	return { xyz.x, xyz.y, xyz.z, a.w*b.w - u.Dot( v ) };
}

RnVector3 RnVehicleBodies::GetWheelForward( int i ) const
{
	return GetWheelPlaneOrientation(i).Rotate( {1,0,0} );
}

RnVector3 RnVehicleBodies::GetWheelLeft( int i ) const
{
	return GetWheelPlaneOrientation( i ).Rotate( {0,1,0} );
}

RnVector3 RnVehicleBodies::GetWheelUp( int i ) const
{
	return GetWheelPlaneOrientation(i).Rotate( {0,0,1} );
}

float RnVehicleBodies::GetWheelRadius( int i ) const
{
	return wheels[i].radius;
}

float RnVehicleBodies::GetWheelHalfThickness( int i ) const
{
	return wheels[i].halfThickness;
}

float RnVehicleBodies::GetWheelSpinAngle( int i ) const
{
	RnVector3 up = GetChassisUp();
	return -std::atan2( up.Dot( GetWheelForward(i) ), up.Dot( GetWheelUp(i) ) );
}

float RnVehicleBodies::GetWheelSpinAngularVelocity( int i ) const
{
	return GetWheelLeft(i).Dot( GetWheelBody(i)->angularVelocity );
}

const RnVector3* RnVehicleBodies::GetWheelGJKHullVertices( int i ) const
{
	return wheels[i].vertices.data();
}

int RnVehicleBodies::GetWheelGJKHullVertexCount( int i ) const
{
	return int( wheels[i].vertices.size() );
}

float RnVehicleBodies::GetForwardSpeed() const
{
	return GetChassisForward().Dot( GetVelocity() );
}

float RnVehicleBodies::GetGroundSpeed() const
{
	RnVector3 v = GetVelocity();
	return std::sqrt( v.x*v.x + v.y*v.y );
}

float RnVehicleBodies::GetVerticalSpeed() const
{
	return GetVelocity().z;
}

RnVector3 RnVehicleBodies::GetVelocity() const
{
	return chassis->linearVelocity;
}

RnVector3 RnVehicleBodies::GetAngularVelocity() const
{
	return chassis->angularVelocity;
}

void RnVehicleBodies::RefreshWheelContacts()
{
	for ( RnVehicleBodies::Wheel& w : wheels )
	{
		RnWorld* world = w.body->world;

		for ( RnContactEdge* edge = w.body->contacts; edge; )
		{
			RnContact* contact = edge->contact;
			edge = edge->next;
			world->RemoveContact( contact, true );
		}

		RnListNode<RnShape>& shapes = w.body->shapes;

		if ( world->broadphase )
			for ( RnListNode<RnShape>* n = shapes.next; n != &shapes; n = n->next )
				world->broadphase->TouchProxy( static_cast<RnShape*>(n)->proxy );
	}
}

RnVehicleBodies::~RnVehicleBodies()
{
	for ( RnVehicleBodies::Wheel& w : wheels )
	{
		w.body->allowTOI = true;
		w.body->isVehicleWheel = false;
	}

	RefreshWheelContacts();
}

void RnVehicleBodies::BuildGJKHullVerts( float radius, float halfThickness, RnArray<RnVector3>& vertices )
{
	constexpr int segments = 64;
	vertices.resize(segments);

	for ( int i = 0; i < segments; ++i )
	{
		float angle = i * (RnGeometryMath::TwoPi / segments);
		vertices[i] = RnVector3{ std::cos(angle), 0, std::sin(angle) } * (radius - halfThickness);
	}
}

RnVehicleBodies::RnVehicleBodies( RnVehicleDesc const& config )
{
	chassis = config.chassis;
	axes = config.axes;
	chassis->SetGravityScale( config.gravityScale, true );
	totalMass = chassis->inverseMass > 0 ? 1 / chassis->inverseMass : 0;

	for ( const RnVehicleDesc::Wheel& desc : config.wheels )
	{
		RnVehicleBodies::Wheel& w = wheels.emplace_back();
		w.body = desc.body;
		w.body->allowTOI = false;
		w.body->isVehicleWheel = true;
		w.joint = desc.joint;
		w.body->SetGravityScale( config.gravityScale, true );

		if ( w.body->inverseMass > 0 )
			totalMass += 1 / w.body->inverseMass;

		w.localPlane = w.joint->frames[w.joint->bodies[0] != w.body].orientation;
		w.radius = rnComputeHalfExtent( w.body, w.localPlane.Rotate( {0,0,1} ) );
		w.halfThickness = rnComputeHalfExtent( w.body, w.localPlane.Rotate( {0,1,0} ) );
		BuildGJKHullVerts( w.radius, w.halfThickness, w.vertices );
	}

	if ( config.totalMass > 0 )
		totalMass = config.totalMass;
}

RnVehicleBodies::CastResult RnVehicleBodies::CastWheel( int i, RnVector3 const& startPosition, RnVector3 const& displacement ) const
{
	const RnVehicleBodies::Wheel& wheel = wheels[i];
	const RnListNode<RnShape>& shapes = wheel.body->shapes;
	const RnBroadphase* broadphase = wheel.body->world->broadphase;

	if ( !broadphase || shapes.next == &shapes || wheel.vertices.empty() )
		return {};

	RnGeometry geometry{ int(wheel.vertices.size()), wheel.vertices.data(), wheel.halfThickness };
	RnTransform start{ startPosition, GetWheelPlaneOrientation(i) };
	RnVector3 end = startPosition + displacement;
	RnBounds3 bounds = geometry.ComputeBounds( start );
	const RnFilter& filter = static_cast<const RnShape*>(shapes.next)->filter;
	RnWheelCastCallback callback;
	callback.vehicle = this;
	std::memcpy( &callback.category, filter.data, 4 );
	std::memcpy( &callback.mask, filter.data + 4, 4 );

	float fraction = 1;

	for ( const RnDynamicTree& tree : broadphase->trees )
	{
		fraction = tree.CastShape( start, end, geometry, bounds, fraction, callback );

		if ( fraction == 0 )
			break;
	}

	return callback.fraction < 1 ? static_cast<CastResult>(callback) : CastResult{};
}
