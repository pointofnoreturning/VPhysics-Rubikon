//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#include "vrn_drag_controller.h"
#include "vrn_util.h"
#include "vrn_object.h"
#include "rubikon/world.h"
#include "rubikon/rnmath.inl"
#include "tier1/convar.h"

static ConVar vrn_drag_enable( "vrn_drag_enable", "1", FCVAR_CHEAT );

void VRnPhysicsDragController::OnPreSimulate( float dt )
{
	if ( !vrn_drag_enable.GetBool() )
		return;

	for ( RnBody* body : world->activeBodies )
	{
		if ( !body )
			continue;

		CPhysicsObject* object = ObjectFromBody(body);
		if ( !object || !object->IsDragEnabled() || !object->IsMoveable() )
			continue;

		auto apply = [&]( RnVector3& velocity, float fraction )
		{
			if ( fraction >= 0 )
				return;

			RnVector3 result = velocity + velocity * std::max(-1.f,fraction);
			if ( result.LengthSquared() > 0 )
				body->WakeUp();

			velocity = result;
		};

		RnVector3 linear = body->linearVelocity * InchesToMetres;
		RnVector3 angular = body->transform.InverseRotate( body->angularVelocity );
		apply(body->linearVelocity, -.5f*object->GetLinearDragInDirection(linear)*density*dt);

		apply(body->angularVelocity, -object->GetAngularDragInDirection(angular)*density*dt);
	}
}
