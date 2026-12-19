//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#include "rubikon/vehicleaero.h"
#include "rubikon/geometry.inl"
#include <cfloat>
#include "rubikon/body.h"
#include "rubikon/shape.h"
#include "rubikon/vehicle.h"
#include <algorithm>
#include <cmath>

RnVehicleAero::RnVehicleAero( RnVehicleDesc const& desc, RnVehicleBodies const& bodies )
{
	linearDrag = desc.linearDrag;
	angularDrag = desc.angularDrag;
	frontCoefficients = desc.frontDownforce;
	rearCoefficients = desc.rearDownforce;
	RnBody* chassis = bodies.chassis;
	chassis->linearDamping = desc.linearDamping;
	chassis->angularDamping = desc.angularDamping;

	for ( const RnVehicleDesc::Wheel& w : desc.wheels )
	{
		w.body->linearDamping = w.linearDamping;
		w.body->angularDamping = w.angularDamping;
	}

	RnListNode<RnShape>& shapes = chassis->shapes;
	RnVector3 limit{ FLT_MAX, FLT_MAX, FLT_MAX };
	RnBounds3 bounds{ limit, -limit };

	for ( RnListNode<RnShape>* n = shapes.next; n != &shapes; n = n->next )
		bounds = RnGeometryMath::Merge( bounds, static_cast<RnShape*>( n )->ComputeBounds( {{},{0,0,0,1}} ) );

	// Reconstruct both corners after merging, including the empty-box case.
	RnVector3 center = RnGeometryMath::BoundsCenter( bounds );
	RnVector3 half = (bounds.maxs - bounds.mins) * 0.5f;
	RnVector3 axis = bodies.GetLocalChassisForward();
	float lo = (center - half - chassis->localMassCenter).Dot( axis );
	float hi = (center + half - chassis->localMassCenter).Dot( axis );

	if ( hi < lo )
		std::swap( lo, hi );

	dragOffset = desc.dragPosition > 0 ? desc.dragPosition*hi : -desc.dragPosition*lo;
	frontOffset = desc.downforcePosition*hi;
	rearOffset = desc.downforcePosition*lo;
}

RnVehicleAero::~RnVehicleAero()
{
}

static void AddForceAtLever( RnBody& body, RnVector3 lever, RnVector3 force )
{
	if ( body.type != RnBodyType::Dynamic || force.LengthSquared() == 0 )
		return;

	body.WakeUp();

	if ( !body.asleep )
	{
		body.force += force;
		body.torque += lever.Cross( force );
	}
}

static float Drag( float speed, float coefficient, float inverseMass, float dt )
{
	float force = speed*speed*coefficient;

	if ( inverseMass > 0 && dt > 0 )
		force = std::min( force, std::abs(speed)/(inverseMass*dt) );

	return -std::copysign( 1.0f, speed ) * force;
}

void RnVehicleAero::UpdateDrag( float dt, RnVehicleBodies const& bodies )
{
	RnBody& body = *bodies.chassis;
	const RnVector3 axes[] = { bodies.GetChassisForward(), bodies.GetChassisLeft(), bodies.GetChassisUp() };
	linearDragLever = axes[0] * dragOffset;
	RnVector3 velocity = body.linearVelocity + body.angularVelocity.Cross( linearDragLever );
	const float linear[] = { linearDrag.x, linearDrag.y, linearDrag.z };
	const float angular[] = { angularDrag.x, angularDrag.y, angularDrag.z };
	linearDragForce = angularDragTorque = {};

	for ( int i = 0; i < 3; ++i )
	{
		RnVector3 axis = axes[i], arm = linearDragLever.Cross( axis );
		float inverse = body.inverseMass + arm.Dot( body.inverseInertia * arm );
		float inertia = axis.Dot( body.inverseInertia * axis );
		float f = Drag( velocity.Dot( axis ), linear[i], inverse, dt );
		constexpr double degreesPerRadian = 180 / std::numbers::pi;
		constexpr float angularScale = float(degreesPerRadian * degreesPerRadian);
		float t = Drag( body.angularVelocity.Dot( axis ), angular[i]*angularScale, inertia, dt );
		linearDragForce += axis * f;
		angularDragTorque += axis * t;
	}

	AddForceAtLever( body, linearDragLever, linearDragForce );

	if ( body.type == RnBodyType::Dynamic && angularDragTorque.LengthSquared() > 0 )
	{
		body.WakeUp();

		if ( !body.asleep )
			body.torque += angularDragTorque;
	}
}

void RnVehicleAero::UpdateDownforce( RnVehicleBodies const& bodies )
{
	RnBody& body = *bodies.chassis;
	RnVector3 forward = bodies.GetChassisForward(), left = bodies.GetChassisLeft(), up = bodies.GetChassisUp();
	frontDownforceLever = forward * frontOffset;
	rearDownforceLever = forward * rearOffset;
	auto downforce = [&]( RnVector3 lever, RnVector3 coeff )
	{
		RnVector3 velocity = body.linearVelocity + body.angularVelocity.Cross( lever );
		float x = velocity.Dot( forward ), y = velocity.Dot( left ), z = velocity.Dot( up );
		return up * (-(x*x*coeff.x + y*y*coeff.y + z*z*coeff.z));
	};
	frontDownforce = downforce( frontDownforceLever, frontCoefficients );
	rearDownforce = downforce( rearDownforceLever, rearCoefficients );
	AddForceAtLever( body, frontDownforceLever, frontDownforce );
	AddForceAtLever( body, rearDownforceLever, rearDownforce );
}

void RnVehicleAero::OnPreSolve( float dt, RnVehicleBodies const& bodies )
{
	if ( bodies.chassis->asleep )
		return;

	UpdateDrag( dt, bodies );
	UpdateDownforce( bodies );
}

RnVector3 RnVehicleAero::GetLinearDragLever() const
{
	return linearDragLever;
}

RnVector3 RnVehicleAero::GetFrontDownforceLever() const
{
	return frontDownforceLever;
}

RnVector3 RnVehicleAero::GetRearDownforceLever() const
{
	return rearDownforceLever;
}

RnVector3 RnVehicleAero::GetLinearDragForce() const
{
	return linearDragForce;
}

RnVector3 RnVehicleAero::GetAngularDragTorque() const
{
	return angularDragTorque;
}

RnVector3 RnVehicleAero::GetFrontDownforce() const
{
	return frontDownforce;
}

RnVector3 RnVehicleAero::GetRearDownforce() const
{
	return rearDownforce;
}
