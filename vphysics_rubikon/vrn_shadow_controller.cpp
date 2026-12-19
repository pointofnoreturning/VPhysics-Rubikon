//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#include "vrn_shadow_controller.h"
#include "vrn_friction_snapshot.h"
#include "rubikon/world.h"
#include "rubikon/rnmath.inl"
#include "vrn_util.h"

static RnVector3 ComputeController( RnVector3 current, RnVector3 error, float speed, float damping, float scale, float factor, RnVector3* impulse )
{
	auto limit = []( RnVector3 v, float maximum )
	{
		if ( !(maximum > 0) )
			return RnVector3{};

		float length = v.Length();
		return length > maximum ? v * (maximum/length) : v;
	};

	if ( current.LengthSquared() < 1e-6f )
		current = {};

	RnVector3 drive = limit( error * scale, speed );
	if ( impulse )
		*impulse = drive;

	return current + limit(current * (-factor),damping) + drive;
}

void ConvertShadowControllerToRubikon( const hlshadowcontrol_params_t& p, VRnShadowState& s )
{
	s.target = {SourceToVrn::Unitless(p.targetPosition), SourceToVrn::Angle(p.targetRotation)};
	s.maxAngular = p.maxAngular*SourceToVrn::RadiansPerDegree;
	s.maxDampAngular = p.maxDampAngular*SourceToVrn::RadiansPerDegree;
	s.maxSpeed = p.maxSpeed;
	s.maxDampSpeed = p.maxDampSpeed;
	s.dampFactor = p.dampFactor;
	s.teleportDistance = p.teleportDistance;
}

void VRnConvertShadowControllerToHL( const VRnShadowState& s, hlshadowcontrol_params_t& p )
{
	p.targetPosition = VrnToSource::Unitless(s.target.position);
	VrnToSource::Angle(s.target.orientation,p.targetRotation);
	p.maxAngular = s.maxAngular*VrnToSource::DegreesPerRadian;
	p.maxDampAngular = s.maxDampAngular*VrnToSource::DegreesPerRadian;
	p.maxSpeed = s.maxSpeed;
	p.maxDampSpeed = s.maxDampSpeed;
	p.dampFactor = s.dampFactor;
	p.teleportDistance = s.teleportDistance;
}

float ComputeShadowController( CPhysicsObject* object, VRnShadowState& s, float seconds, float dt )
{
	float remaining = std::max(0.f,seconds-dt);
	float fraction = seconds <= 0 ? 1 : std::min(dt/seconds,1.f);
	if ( fraction <= 0 )
		return remaining;

	RnBody* b = object->body;
	RnVector3 pos = b->transform.position;
	RnVector3 delta = s.target.position - pos;
	if ( s.teleportDistance > 0 )
	{
		const RnVector3 last = s.lastPosition;
		const bool initial = last.x == 0 && last.y == 0 && last.z == 0;
		const RnVector3 error = initial ? delta : pos - last;
		if ( error.LengthSquared() > s.teleportDistance*s.teleportDistance )
		{
			b->SetPosition( s.target.position, true );
			b->SetOrientation( s.target.orientation, true );
			b->MoveProxies();
			delta = {};
		}
	}

	float scale = (1.f / dt) * fraction;
	RnVector3 linear = ComputeController(b->linearVelocity,delta,s.maxSpeed,s.maxDampSpeed,scale,s.dampFactor,&s.impulse);

	StoreVelocity(b,b->linearVelocity,linear);
	s.lastPosition = pos + linear * dt;

	RnQuaternion q = s.target.orientation * b->transform.orientation.Conjugate();
	RnVector3 axis{q.x,q.y,q.z};
	const float squared = axis.LengthSquared() + q.w*q.w;
	RnVector3 turn{};
	if ( squared > RnGeometryMath::ZeroThreshold )
	{
		const float length = std::sqrt(squared);
		axis /= length;
		float w = q.w / length;
		if ( w < 0 )
		{
			axis = -axis;
			w = -w;
		}

		if ( w < 1 )
			turn = axis.UnitOr( {} ) * (2*std::acos(w));
	}

	RnVector3 angular = ComputeController(b->angularVelocity,turn,s.maxAngular,s.maxDampAngular,scale,s.dampFactor,nullptr);

	StoreVelocity(b,b->angularVelocity,angular);
	return remaining;
}

CPhysicsShadowController::CPhysicsShadowController( CPhysicsObject* object, bool move, bool rotate )
	: translation(move)
	, rotation(rotate)
{
	tracked.SetObject(object);
	AttachObject();
}

void CPhysicsShadowController::AttachObject()
{
	CPhysicsObject* o = tracked.object;
	damping = o->body->angularDamping;
	inertia = o->inertia;
	mass = o->GetMass();
	material = o->GetMaterialIndex();
	state.target = o->body->transform;
	UseShadowMaterial(true);
	o->body->angularDamping = 0;
	if ( !rotation )
		o->SetInertiaInMetres({1e15f,1e15f,1e15f});

	if ( !translation )
	{
		o->SetMass(50000);
		o->EnableGravity(false);
		if ( !rotation && !o->kinematic )
		{
			o->kinematic = true;
			o->UpdateLayer();
		}
	}

	callbacks = o->GetCallbackFlags();
	o->SetCallbackFlags((callbacks & 0xffcd) | 0x10);
	o->EnableDrag(false);
	state.lastPosition = {};
}

void CPhysicsShadowController::DetachObject()
{
	CPhysicsObject* o = tracked.object;
	if ( !o )
		return;

	if ( !(o->callbacks & 0x400) )
	{
		o->body->angularDamping = damping;
		o->SetMass(mass);
		o->SetCallbackFlags(callbacks);
		o->EnableDrag(true);
		o->EnableGravity(true);
		UseShadowMaterial(false);
		o->SetInertiaInMetres(inertia);
		if ( o->kinematic )
		{
			o->kinematic = false;
			o->UpdateLayer();
		}
	}

	if ( o->shadow == this )
		o->SetShadowController(nullptr);

	tracked.SetObject(nullptr);
}

CPhysicsShadowController::~CPhysicsShadowController()
{
	DetachObject();
}

void CPhysicsShadowController::Update( const Vector& p, const QAngle& a, float time )
{
	RnTransform old = state.target;
	state.target = {SourceToVrn::Unitless(p), SourceToVrn::Angle(a)};
	remaining = std::max(0.f,time);
	enabled = true;
	RnVector3 d = old.position - state.target.position;
	RnQuaternion q = old.orientation, r = state.target.orientation;
	float turn = std::abs(q.x-r.x)+std::abs(q.y-r.y)+std::abs(q.z-r.z)+std::abs(q.w-r.w);
	constexpr float wakeDistance = 0.0001f * MetresToInches;
	if ( tracked.object && (d.LengthSquared() >= wakeDistance * wakeDistance || turn >= 1e-8f) )
		tracked.object->Wake();
}

void CPhysicsShadowController::MaxSpeed( float speed, float angular )
{
	state.maxAngular = state.maxDampAngular = angular;
	state.maxSpeed = state.maxDampSpeed = speed*MetresToInches;
}

void CPhysicsShadowController::GetMaxSpeed( float* speed, float* angular )
{
	if ( speed )
		*speed = state.maxSpeed/MetresToInches;

	if ( angular )
		*angular = state.maxAngular;
}

void CPhysicsShadowController::StepUp( float height )
{
	if ( !tracked.object )
		return;

	RnBody* b = tracked.object->body;
	b->SetPosition(b->transform.position + RnVector3{0,0,height},true);
	b->MoveProxies();
}

void CPhysicsShadowController::SetTeleportDistance( float d )
{
	state.teleportDistance = d;
}

float CPhysicsShadowController::GetTeleportDistance()
{
	return state.teleportDistance;
}

bool CPhysicsShadowController::AllowsTranslation()
{
	return translation;
}

bool CPhysicsShadowController::AllowsRotation()
{
	return rotation;
}

void CPhysicsShadowController::SetPhysicallyControlled( bool value )
{
	physical = value;
}

bool CPhysicsShadowController::IsPhysicallyControlled()
{
	return physical;
}

int CPhysicsShadowController::GetPriority() const
{
	return 500;
}

void CPhysicsShadowController::GetLastImpulse( Vector* out )
{
	if ( out )
		*out = VrnToSource::Unitless(state.impulse);
}

void CPhysicsShadowController::UseShadowMaterial( bool use )
{
	if ( tracked.object )
		tracked.object->SetMaterialIndex(use ? 0xf000 : material);
}

void CPhysicsShadowController::ObjectMaterialChanged( int index )
{
	if ( tracked.object )
		material = index;
}

float CPhysicsShadowController::GetTargetPosition( Vector* p, QAngle* a )
{
	if ( p )
		*p = VrnToSource::Unitless(state.target.position);

	if ( a )
		VrnToSource::Angle(state.target.orientation,*a);

	return remaining;
}

void CPhysicsShadowController::OnPreSimulate( float dt )
{
	CPhysicsObject* o = tracked.object;
	if ( !o || o->IsAsleep() )
		return;

	RnBody* b = o->body;
	float t = 100*dt;
	float decay = 3*t*t >= 0.5f ? std::exp(-t) : 1-t;
	StoreVelocity(b,b->angularVelocity,b->angularVelocity * decay);
	if ( !enabled )
	{
		state.lastPosition = {};
		return;
	}

	ComputeShadowController(o,state,remaining,dt);
	if ( translation )
	{
		const float gravity = dt * b->world->gravity.z;
		if ( gravity > state.impulse.z )
		{
			IPhysicsFrictionSnapshot* snapshot = o->CreateFrictionSnapshot();
			for ( ; snapshot->IsValid(); snapshot->NextFrictionData() )
			{
				Vector normal;
				snapshot->GetSurfaceNormal(normal);
				if ( normal.z < -0.7f )
					break;
			}

			const bool supported = snapshot->IsValid();
			o->DestroyFrictionSnapshot(snapshot);

			if ( supported )
			{
				const float correction = gravity - state.impulse.z;
				RnVector3 v = b->linearVelocity;
				v.z += correction;
				StoreVelocity(b,b->linearVelocity,v);
				state.impulse.z += correction;
			}
		}
	}

	remaining = std::max(0.f,remaining-dt);
}

void CPhysicsShadowController::WriteToTemplate( vphysics_save_cshadowcontroller_t& s )
{
	s.object = tracked.object;
	s.secondsToArrival = remaining;
	s.saveRot = {{damping,damping,damping}};
	s.savedRI = {{inertia.x,inertia.y,inertia.z}};
	s.savedMass = mass;
	s.savedMaterial = material;
	s.savedFlags = callbacks;
	s.enable = enabled;
	s.allowPhysicsMovement = translation;
	s.allowPhysicsRotation = rotation;
	s.isPhysicallyControlled = physical;
	VRnConvertShadowControllerToHL(state,s.shadowParams);
}

void CPhysicsShadowController::InitFromTemplate( const vphysics_save_cshadowcontroller_t& s )
{
	tracked.SetObject(s.object);
	remaining = s.secondsToArrival;
	damping = s.saveRot.value[0];
	inertia = {s.savedRI.value[0],s.savedRI.value[1],s.savedRI.value[2]};
	mass = s.savedMass;
	material = s.savedMaterial;
	callbacks = s.savedFlags;
	enabled = s.enable;
	translation = s.allowPhysicsMovement;
	rotation = s.allowPhysicsRotation;
	physical = s.isPhysicallyControlled;
	ConvertShadowControllerToRubikon(s.shadowParams,state);
	if ( !translation && !rotation && s.object && !s.object->kinematic )
	{
		s.object->kinematic = true;
		s.object->UpdateLayer();
	}
}

CPhysicsShadowController::CPhysicsShadowController( const vphysics_save_cshadowcontroller_t& s )
{
	InitFromTemplate(s);
}
