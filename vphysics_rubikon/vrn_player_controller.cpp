//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#include "vrn_player_controller.h"
#include "rubikon/rnmath.inl"
#include "vrn_util.h"
#include "rubikon/wheelcontact.h"
#include "rubikon/world.h"
#include "tier1/convar.h"

ConVar vrn_player_disable("vrn_player_disable","0",0,"Whether or not to disable the player controller");
ConVar vrn_player_disable_touching_check("vrn_player_disable_touching_check","0",0,
	"Whether or not to disable the player controller's touching check.");
ConVar vrn_player_skin("vrn_player_skin","0.7",FCVAR_CHEAT,"How much the player's physics hull is inflated in inches.");
ConVar vrn_player_depenetration_iterations("vrn_player_depenetration_iterations","4",FCVAR_CHEAT,
	"Max passes of the player's post-step depenetration.");
ConVar vrn_player_depenetration_max_correction("vrn_player_depenetration_max_correction","4",FCVAR_CHEAT,
	"Max distance (inches) the player is moved by the post-step depenetration in one step.");
ConVar vrn_player_debug("vrn_player_debug","0",FCVAR_CHEAT,
	"Print the player controller's state every step (target, velocities, shadow velocity).");
ConVar vrn_player_depenetration_debug("vrn_player_depenetration_debug","0",FCVAR_CHEAT,
	"Report the player's post-step depenetration corrections.");

void VRnPlayerControllerListenerAttachment::OnVRnObjectAttached( CPhysicsObject* object )
{
	object->EnableDrag(false);
	savedAngularDamping = object->body->angularDamping;
	object->body->angularDamping = 100;
	object->callbacks |= CALLBACK_IS_PLAYER_CONTROLLER;
	object->UpdateLayer();
	object->SetHullInflation(vrn_player_skin.GetFloat());
	object->body->allowTOI = false;
}

void VRnPlayerControllerListenerAttachment::OnVRnObjectDetached( CPhysicsObject* object, bool destroyed )
{
	if ( destroyed )
		return;

	object->body->angularDamping = savedAngularDamping;
	object->callbacks &= ~CALLBACK_IS_PLAYER_CONTROLLER;
	object->UpdateLayer();
	object->SetHullInflation(0);
	object->body->allowTOI = true;
}

CPhysicsPlayerController::CPhysicsPlayerController( CPhysicsObject* object )
{
	player.attachment = &attachment;
	player.SetObject(object);
}

CPhysicsPlayerController::~CPhysicsPlayerController() = default;

void CPhysicsPlayerController::SetObject( IPhysicsObject* object )
{
	if ( object == player.object )
		return;

	player.SetObject(static_cast<CPhysicsObject*>(object));
	ground.SetObject(nullptr);
}

void CPhysicsPlayerController::SetEventHandler( IPhysicsPlayerControllerEvent* value )
{
	handler = value;
}

void CPhysicsPlayerController::Jump()
{
}

IPhysicsObject* CPhysicsPlayerController::GetObject()
{
	return player.object;
}

void CPhysicsPlayerController::GetLastImpulse( Vector* out )
{
	if ( out )
		*out = VrnToSource::Unitless(lastImpulse);
}

void CPhysicsPlayerController::SetPushMassLimit( float value )
{
	pushMass = value;
}

void CPhysicsPlayerController::SetPushSpeedLimit( float value )
{
	pushSpeed = value;
}

float CPhysicsPlayerController::GetPushMassLimit()
{
	return pushMass;
}

float CPhysicsPlayerController::GetPushSpeedLimit()
{
	return pushSpeed;
}

bool CPhysicsPlayerController::WasFrozen()
{
	return false;
}

int CPhysicsPlayerController::GetPriority() const
{
	return 501;
}

int CPhysicsPlayerController::GetShadowPosition( Vector* position, QAngle* angles )
{
	return player.object ? player.object->GetShadowPosition(position,angles) : 0;
}

void CPhysicsPlayerController::StepUp( float height )
{
	if ( height && player.object )
	{
		RnBody* body = player.object->body;
		body->SetPosition(body->transform.position + RnVector3{0,0,height},true);
		body->MoveProxies();
	}
}

bool CPhysicsPlayerController::TryTeleportObject()
{
	if ( handler && !handler->ShouldMoveTo(player.object,VrnToSource::Unitless(target)) )
		return false;

	if ( !player.object )
		return false;

	player.object->body->SetPosition(target,true);
	player.object->body->MoveProxies();
	return true;
}

void CPhysicsPlayerController::MaxSpeed( const Vector& velocity )
{
	RnVector3 v = SourceToVrn::Unitless(velocity);
	RnVector3 direction = v.Unit();
	float projection = player.object ? player.object->body->linearVelocity.Dot( direction ) : 0;
	if ( projection > 0 )
		v -= direction * projection * v.Length();

	maxSpeed = v.Abs();
}

void CPhysicsPlayerController::Update( const Vector& position, const Vector& velocity, float seconds, bool, IPhysicsObject* base )
{
	updated = true;
	RnVector3 v = SourceToVrn::Unitless(velocity);
	RnVector3 p = SourceToVrn::Unitless(position);
	if ( !player.object
		|| ((v - targetVelocity).LengthSquared() < 1e-6f && (p - target).LengthSquared() < 1e-6f) )
	{
		return;
	}

	target = p;
	targetVelocity = v;
	remaining = std::max(0.f,seconds);
	player.object->body->WakeUp();
	active = v.LengthSquared() > .1f;
	if ( active )
		MaxSpeed(velocity);

	ground.SetObject(active ? static_cast<CPhysicsObject*>(base) : nullptr);
	if ( ground.object )
		localTarget = ground.object->body->transform.InverseTransformPoint( target );
}

RnVector3 CPhysicsPlayerController::GroundVelocity() const
{
	if ( !ground.object )
		return {};

	RnBody* b = ground.object->body;
	RnVector3 arm = b->transform.orientation.Rotate( localTarget - b->localMassCenter );
	return b->linearVelocity + b->angularVelocity.Cross( arm );
}

void CPhysicsPlayerController::GetShadowVelocity( Vector* out )
{
	if ( out )
	{
		*out = player.object
			? VrnToSource::Unitless(player.object->body->linearVelocity - GroundVelocity())
			: Vector(0,0,0);
	}
}

constexpr float contactTolerance = RnGeometryMath::LinearSlop;

static float GetManifoldPointSeparation( const RnContact* contact, const RnManifold& m, int i )
{
	RnVector3 a = contact->bodies[0]->transform.TransformPoint( m.points[i].localPointA );
	RnVector3 b = contact->bodies[1]->transform.TransformPoint( m.points[i].localPointB );
	return (b - a).Dot( m.normal );
}

template<class Visit>
static void VisitManifolds( RnBody* body, Visit visit )
{
	for ( RnContactEdge* edge = body->contacts; edge; edge = edge->next )
	{
		RnContact* c = edge->contact;
		CPhysicsObject* other = ObjectFromBody(edge->other);
		if ( !other || c->shapes[0]->IsSensor() || c->shapes[1]->IsSensor() || other->IsTrigger() )
			continue;

		for ( int i = 0; i < c->manifolds.Count(); ++i )
		{
			if ( c->type == RnContactType::Wheel && static_cast<RnWheelContact*>(c)->IsManifoldCulled(i) )
				continue;

			RnManifold& m = c->manifolds[i];
			if ( m.pointCount > 0 )
				visit(other,c,m,c->bodies[0] == body ? m.normal : -m.normal);
		}
	}
}

static float Separation( const RnContact* c, const RnManifold& m )
{
	float distance = FLT_MAX;
	for ( int i = 0; i < m.pointCount; ++i )
		distance = std::min(distance,GetManifoldPointSeparation(c,m,i));

	return distance;
}

static void ComputeController( RnVector3& velocity, const RnVector3& error, const RnVector3& limit, float scale, float damping, RnVector3* impulse )
{
	if ( velocity.LengthSquared() < 1e-6f )
		velocity = {};

	RnVector3 delta = error * scale - velocity * damping;
	delta = (-limit).Max( delta.Min( limit ) );
	velocity += delta;
	if ( impulse )
		*impulse = delta;
}

int CPhysicsPlayerController::GetContactState( unsigned short flags )
{
	if ( vrn_player_disable.GetBool()
		|| vrn_player_disable_touching_check.GetBool()
		|| !player.object
		|| !player.object->IsCollisionEnabled() )
	{
		return 0;
	}

	int state = 0;
	VisitManifolds(player.object->body,[&]( CPhysicsObject* other, RnContact* c, const RnManifold& m, RnVector3 )
	{
		if ( other->IsCollisionEnabled() && other->IsMoveable() && Separation(c,m) <= contactTolerance )
		{
			if ( !other->IsControlledByGame() )
				state |= 1;

			if ( other->GetGameFlags() & flags )
				state |= 2;
		}
	});

	return state;
}

bool CPhysicsPlayerController::IsInContact()
{
	return GetContactState(0) & 1;
}

bool CPhysicsPlayerController::ClampPushVelocity( RnVector3& velocity )
{
	RnBody* body = player.object->body;
	bool supported = false;
	float limit = pushSpeed;
	RnVector3 planes[8];
	int count = 0;
	VisitManifolds(body,[&]( CPhysicsObject* other, RnContact* c, const RnManifold& m, RnVector3 normal )
	{
		if ( other->IsFluid() || Separation(c,m) > contactTolerance )
			return;

		if ( normal.z < -.7f )
			supported = true;

		if ( normal.z <= -.99f )
			return;

		// Once a blocking object is encountered the remaining planes share its zero limit.
		if ( !other->IsMoveable() || other->GetMass() > pushMass )
			limit = 0;

		float speed = velocity.Dot( normal );
		for ( int i = 0; i < m.pointCount && count < 8; ++i )
		{
			if ( GetManifoldPointSeparation(c,m,i) > contactTolerance
				|| speed + body->inverseMass * m.points[i].normalImpulse <= limit )
			{
				continue;
			}

			for ( int j = 0; j < count; ++j )
			{
				if ( planes[j].Dot( normal ) > .99f )
					return;
			}

			planes[count++] = normal;
			return;
		}
	});

	RnVector3 clipped = velocity;
	if ( count == 1 )
	{
		float speed = velocity.Dot( planes[0] );
		if ( speed > limit )
			clipped = velocity + planes[0] * (limit-speed);
	}
	else if ( count == 2 )
	{
		// Leave the intersection direction unnormalized.
		RnVector3 axis = planes[0].Cross( planes[1] );
		clipped = axis * axis.Dot( velocity );
	}
	else if ( count > 2 )
	{
		for ( int i = 0; i < count; ++i )
		{
			if ( velocity.Dot( planes[i] ) > 0 )
				clipped = {};
		}
	}

	RnVector3 delta = clipped - velocity;
	velocity += delta;
	lastImpulse += delta;
	return supported;
}

void CPhysicsPlayerController::OnPreSimulate( float dt )
{
	if ( !player.object )
		return;

	float skin = vrn_player_skin.GetFloat();
	if ( player.object->inflation != skin )
		player.object->SetHullInflation(skin);

	if ( vrn_player_disable.GetBool() || !active || dt <= 0 )
		return;

	if ( ground.object )
		target = ground.object->body->transform.TransformPoint( localTarget );

	RnVector3 base = GroundVelocity();
	RnBody* body = player.object->body;
	RnVector3 velocity = body->linearVelocity - base;
	RnVector3 error = target - body->transform.position;
	if ( error.LengthSquared() > teleportDistance * teleportDistance && TryTeleportObject() )
		return;

	if ( !player.object )
		return;

	body = player.object->body;
	float fraction = remaining <= 0 ? 1 : std::min(dt/remaining,1.f);
	float speed = lastImpulse.Length();
	ComputeController(velocity,error,updated ? maxSpeed : RnVector3{speed,speed,speed},
	                  fraction/dt,damping,updated ? &lastImpulse : nullptr);

	velocity += base;
	if ( ClampPushVelocity(velocity) && lastImpulse.z <= 0 )
	{
		float delta = -body->world->gravity.Length()*dt - lastImpulse.z;
		velocity.z += delta;
		lastImpulse.z += delta;
	}

	RnVector3 before = body->linearVelocity;
	StoreVelocity(body,body->linearVelocity,velocity);
	if ( vrn_player_debug.GetBool() )
	{
		Msg("[player pre] pos z %.2f target dz %.2f | vel before (%.1f %.1f %.1f) controller (%.1f %.1f %.1f) | "
		    "maxspeed (%.0f %.0f %.0f) ground %s updated %d\n",
		    body->transform.position.z,error.z,before.x,before.y,before.z,velocity.x,velocity.y,velocity.z,
		    maxSpeed.x,maxSpeed.y,maxSpeed.z,ground.object ? ground.object->GetName() : "none",updated);
	}

	updated = false;
	remaining = std::max(0.f,remaining-dt);
}

bool CPhysicsPlayerController::DepenetratePlayerObject()
{
	RnBody* body = player.object->body;
	float tolerance = contactTolerance - .5f * player.object->inflation;
	float limit = std::max(0.f,vrn_player_depenetration_max_correction.GetFloat());
	int passes = std::max(1,vrn_player_depenetration_iterations.GetInt());
	RnVector3 correction{}, normals[16];
	int count = 0;
	bool resolved = false;
	for ( int pass = 0; pass < passes && !resolved; ++pass )
	{
		resolved = true;
		VisitManifolds(body,[&]( CPhysicsObject* other, RnContact* c, const RnManifold& m, RnVector3 normal )
		{
			if ( other->IsFluid() )
				return;

			float distance = Separation(c,m);
			if ( distance >= tolerance )
				return;

			// Later manifolds see the new pose. Cap the total displacement for the step.
			RnVector3 next = correction + normal * (distance-tolerance);
			float length = next.Length();
			if ( length > limit )
				next *= (limit/length);

			body->SetPosition(body->transform.position + (next - correction),true);
			correction = next;
			resolved = false;
			if ( count < 16 && (!other->IsMoveable() || other->GetMass() > pushMass) )
				normals[count++] = -normal;
		});
	}

	if ( correction.LengthSquared() > 0 )
	{
		body->MoveProxies();
		body->WakeUp();
		RnVector3 velocity = body->linearVelocity;
		for ( int i = 0; i < count; ++i )
		{
			float speed = velocity.Dot( normals[i] );
			if ( speed < 0 )
				velocity -= normals[i] * speed;
		}

		StoreVelocity(body,body->linearVelocity,velocity);
		if ( vrn_player_depenetration_debug.GetBool() )
		{
			Msg("VRn player controller: depenetrated by [%.3f %.3f %.3f] (%.3f)\n",
			    correction.x,correction.y,correction.z,correction.Length());
		}
	}

	return resolved;
}

void CPhysicsPlayerController::OnPostSimulate( float )
{
	CPhysicsObject* object = player.object;
	if ( vrn_player_disable.GetBool() || !object )
		return;

	if ( vrn_player_debug.GetBool() )
	{
		Vector v;
		GetShadowVelocity(&v);
		Msg("[player post] pos z %.2f shadow vel (%.1f %.1f %.1f) in contact %d\n",
		    object->body->transform.position.z,v.x,v.y,v.z,IsInContact());
	}

	if ( object->IsCollisionEnabled()
		&& object->IsMotionEnabled()
		&& object->body->contacts
		&& !DepenetratePlayerObject()
		&& vrn_player_depenetration_debug.GetBool() )
	{
		Msg("VRn player controller: penetration not fully resolved this step.\n");
	}
}
