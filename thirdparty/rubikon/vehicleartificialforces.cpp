//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#include "rubikon/vehicleartificialforces.h"
#include "rubikon/rnmath.inl"
#include "rubikon/body.h"
#include "rubikon/shape.h"
#include "rubikon/contact.h"
#include "rubikon/vehicle.h"
#include <algorithm>
#include <cmath>

RnVehicleArtificialForces::RnVehicleArtificialForces( RnVehicleDesc const& desc )
{
	thrustScale = desc.thrustScale;
	yawDamping = desc.yawDamping;
	yawSteeringThreshold = desc.yawSteeringThreshold;
}

RnVehicleArtificialForces::~RnVehicleArtificialForces()
{
}

float RnVehicleArtificialForces::GetHighCenteredThrustImpulse() const
{
	return highCenteredThrustImpulse;
}

float RnVehicleArtificialForces::GetStraighteningYawDamping() const
{
	return straighteningYawDamping;
}

void RnVehicleArtificialForces::SetArtificialDrag( float value )
{
	artificialDrag = value;
}

void RnVehicleArtificialForces::ApplyHighCenteredThrust( RnVehicleBodies const& bodies, RnVehicleDrivetrain const& drivetrain )
{
	RnBody& body = *bodies.chassis;
	RnVector3 up = bodies.GetChassisUp();
	float load = 0;

	for ( RnContactEdge* e = body.contacts; e; e = e->next )
	{
		const RnContact* c = e->contact;

		if ( c->shapes[0]->IsSensor() || c->shapes[1]->IsSensor() )
			continue;

		bool first = c->bodies[0] == &body;
		float friction = c->shapes[first]->GetFriction();

		for ( RnManifold* m = c->manifolds.first; m != c->manifolds.last; ++m )
		{
			float alignment = std::max( 0.0f, (first ? -1 : 1)*m->normal.Dot( up ) );

			for ( int i = 0; i < m->pointCount; ++i )
				load += m->points[i].normalImpulse * friction * alignment;
		}
	}

	highCenteredThrustImpulse = drivetrain.GetThrottle()*thrustScale*load;

	if ( body.type == RnBodyType::Dynamic && highCenteredThrustImpulse != 0 )
	{
		body.WakeUp();

		if ( !body.asleep )
			body.linearVelocity += bodies.GetChassisForward() * (highCenteredThrustImpulse*body.inverseMass);
	}
}

void RnVehicleArtificialForces::ApplyStraighteningYawDamping( float dt, RnVehicleBodies const& bodies, RnVehicleSteering const& steering )
{
	RnBody& body = *bodies.chassis;
	RnVector3 up = bodies.GetChassisUp();
	float yaw = body.angularVelocity.Dot( up );
	float steer = std::abs( steering.GetSteeringInput() );
	float blend = yawSteeringThreshold > 0
		? std::clamp( 1-steer/yawSteeringThreshold, 0.0f, 1.0f )
		: float(steer == 0);

	straighteningYawDamping = blend*yawDamping*dt;
	float scale = straighteningYawDamping < 0.5f
		? 1/(1+straighteningYawDamping)
		: std::exp(-straighteningYawDamping);

	if ( body.type != RnBodyType::Static )
	{
		body.angularVelocity += up * (yaw*scale-yaw);

		if ( body.angularVelocity.Dot( body.angularVelocity ) > 0 )
			body.WakeUp();
	}
}

void RnVehicleArtificialForces::ApplyArtificialDrag( float dt, RnVehicleBodies const& bodies )
{
	if ( artificialDrag == 0 )
		return;

	float scale = 1/(1+std::max(0.0f,artificialDrag)*dt);
	auto damp = [scale]( RnBody& body )
	{
		if ( body.type == RnBodyType::Static )
			return;

		body.linearVelocity *= scale;

		if ( body.linearVelocity.Dot( body.linearVelocity ) > 0 )
			body.WakeUp();
	};
	damp( *bodies.chassis );

	for ( const RnVehicleBodies::Wheel& w : bodies.wheels )
		damp( *w.body );
}

void RnVehicleArtificialForces::OnPreSolve( float dt, RnVehicleBodies const& bodies, RnVehicleDrivetrain const& drivetrain, RnVehicleSteering const& steering )
{
	if ( bodies.chassis->asleep )
		return;

	ApplyHighCenteredThrust( bodies, drivetrain );
	ApplyStraighteningYawDamping( dt, bodies, steering );
	ApplyArtificialDrag( dt, bodies );
}
