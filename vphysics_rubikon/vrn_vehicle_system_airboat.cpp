//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#include "vrn_vehicle_system_airboat.h"
#include "rubikon/rnmath.inl"
#include "vrn_environment.h"
#include "vrn_physics.h"
#include "rubikon/body.h"
#include "vrn_util.h"
#include "vrn_surfaceprops.h"
#include "tier1/convar.h"
#include "engine/ivdebugoverlay.h"
#include "cmodel.h"
#include "gametrace.h"
#include <algorithm>
#include <cmath>
#include <cstring>

static ConVar airboatDebug("vrn_vehicle_airboat_debug","0",FCVAR_CHEAT);
static ConVar fixedGravity("vrn_vehicle_airboat_fixed_gravity","1",FCVAR_CHEAT);
constexpr float standardGravity = 9.81f * MetresToInches;
const Vector waterDrag(0.6f * InchesToMetres, 0.005f * InchesToMetres, 0.0025f * InchesToMetres);
const Vector groundDrag(2,1,0.8f);
const Vector targetUp(0,0.17364818f,0.98480773f); // sin and cos of 10 degrees

// Convert one axis at a time to preserve float rounding in the angular gains.
static constexpr float ToSquareInches( float squareMetres )
{
	return squareMetres * MetresToInches * MetresToInches;
}

CPhysicsObject* VRnVehicleSystemAirboat::GetWheel( int index ) const
{
	return index >= 0 && index < count ? wheels[index] : nullptr;
}

void VRnVehicleSystemAirboat::UpdateThrottle( float throttle )
{
	acceleration = std::fabs(throttle) >= 0.01f
		? throttle*(throttle > 0 ? 11 * MetresToInches : 7.5f * MetresToInches)
		: 0;
}

void VRnVehicleSystemAirboat::Shutdown()
{
	if ( body && body->body->GetGravityScale() != 0 )
		body->body->SetGravityScale(1,false);

	for ( CPhysicsObject*& wheel : wheels )
		wheel = nullptr;

	body = nullptr;
}

VRnVehicleSystemAirboat::~VRnVehicleSystemAirboat()
{
	Shutdown();
}

void VRnVehicleSystemAirboat::DrawDebug() const
{
	IVDebugOverlay* overlay = s_Physics.GetDebugOverlay();
	if ( !overlay )
		return;

	for ( int i = 0; i < count; ++i )
	{
		const DebugRay& ray = rays[i];
		Vector point = ray.start + (ray.end-ray.start)*ray.fraction;
		overlay->AddLineOverlay(ray.start,point,0,255,0,true,0);
		overlay->AddLineOverlay(point,ray.end,255,0,0,true,0);
	}
}

Vector VRnVehicleSystemAirboat::GetLocalAngularVelocity() const
{
	RnBody* b = body->body;
	return VrnToSource::Unitless(b->transform.InverseRotate( b->angularVelocity ));
}

void VRnVehicleSystemAirboat::PushAt( const Vector& impulse, const Vector& point )
{
	RnBody* b = body->body;
	if ( b->type != RnBodyType::Dynamic || b->asleep || !(impulse.LengthSqr() > 0) )
		return;

	RnVector3 force = SourceToVrn::Unitless(impulse);
	b->linearVelocity += force * b->inverseMass;
	RnVector3 torque = (SourceToVrn::Unitless(point) - b->worldMassCenter).Cross( force );
	b->angularVelocity += b->inverseInertia * torque;
}

void VRnVehicleSystemAirboat::PushCenter( const Vector& impulse )
{
	RnBody* b = body->body;
	if ( b->type != RnBodyType::Dynamic || b->asleep || !(impulse.LengthSqr() > 0) )
		return;

	RnVector3 force = SourceToVrn::Unitless(impulse);
	b->linearVelocity += force * b->inverseMass;
}

void VRnVehicleSystemAirboat::RotPush( const Vector& impulse )
{
	RnBody* b = body->body;
	if ( b->type != RnBodyType::Dynamic || b->asleep || !(impulse.LengthSqr() > 0) )
		return;

	RnVector3 torque = b->transform.orientation.Rotate( SourceToVrn::Unitless(impulse) );
	b->angularVelocity += b->inverseInertia * torque;
}

void VRnVehicleSystemAirboat::UpdateAirborneState( const Impact_t* impacts )
{
	for ( int i = 0; i < count; ++i )
	{
		if ( impacts[i].hit )
		{
			airborne = weakJump = false;
			return;
		}
	}

	if ( !airborne )
		weakJump = speed < 11 * MetresToInches;

	airborne = true;
}

void VRnVehicleSystemAirboat::DoSimulationPontoonsGround( const VRnPontoonState& spring, const Impact_t& p, float dt )
{
	float compression = p.length - p.distance;
	if ( compression <= 0 )
		return;

	float rate = -DotProduct(p.pointVelocity,p.normal)*DotProduct(p.normal,p.direction);
	float damping = rate > 0 ? spring.damping : spring.compressionDamping;
	float force = compression*spring.stiffness*std::clamp(p.normalScale,0.f,3.f) - damping*rate;
	PushAt(p.normal*(std::max(0.f,force)*dt),p.point);
}

void VRnVehicleSystemAirboat::DoSimulationPontoons( const Impact_t* impacts, float dt )
{
	for ( int i = 0; i < count; ++i )
	{
		if ( impacts[i].hit )
			DoSimulationPontoonsGround(pontoons[i],impacts[i],dt);
		else if ( impacts[i].submerged )
			DoSimulationPontoonsWater(impacts[i],dt);
	}
}

void VRnVehicleSystemAirboat::DoSimulationPontoonsWater( const Impact_t& p, float dt )
{
	PushAt(Vector(0,0,mass*1120.f*std::clamp(p.depth,0.f,0.41f)*dt),p.point);
}

void VRnVehicleSystemAirboat::DoSimulationSteering( float dt )
{
	if ( steering == 0 || acceleration != 0 )
	{
		float threshold = analogSteering ? 2 * MetresToInches : 0.f;
		if ( acceleration < -threshold )
			reverseSteering = true;
		else if ( acceleration > threshold || localVelocity.y > 0 )
			reverseSteering = false;
	}

	float angle = reverseSteering ? -steering : steering;
	float turn = 0;
	if ( std::fabs(angle) > 0.01f )
	{
		if ( std::fabs(previousSteering) < 0.01f || (previousSteering < 0) != (angle < 0) )
			steeringTime = 0;

		float input = analogSteering ? std::fabs(angle) : steeringTime;
		steeringTime += dt;
		turn = -std::copysign(ToSquareInches(0.00045f) + ToSquareInches(0.0018f)*std::clamp(input*2,0.f,1.f),angle);
	}

	previousSteering = angle;
	float yaw = GetLocalAngularVelocity().z;
	constexpr float quadraticDrag = 0.062000118f; // Approximately ToSquareInches(0.00004f).
	float resistance = std::copysign(ToSquareInches(0.001f)*std::fabs(yaw) + quadraticDrag*yaw*yaw, yaw);
	RotPush(Vector(0,0,(turn-resistance)*mass/dt));
}

VRnVehicleSystemAirboat::VRnVehicleSystemAirboat( VRnVehicleSystemDesc const& arg0 )
{
	environment = arg0.environment;
	body = arg0.body;
	trace = arg0.gameTrace;
	count = std::min(arg0.wheelCount,4);
	body->SetVelocityInstantaneous(&vec3_origin,&vec3_origin);
	for ( int i = 0; i < count; ++i )
	{
		rays[i].start.Init();
		rays[i].end.Init();
		int axle = i/std::max(1,arg0.wheelsPerAxle);
		const vehicle_suspensionparams_t& spring = arg0.params->axles[axle].suspension;
		pontoons[i] = {arg0.traces[i],spring.springConstant*arg0.bodyMass,
			spring.springDamping*arg0.bodyMass,spring.springDampingCompression*arg0.bodyMass};

		wheels[i] = arg0.wheels[i];
		if ( wheels[i] )
		{
			wheels[i]->EnableCollisions(false);
			wheels[i]->EnableGravity(false);
			wheels[i]->EnableMotion(false);
		}
	}

	body->SetCallbackFlags(body->GetCallbackFlags() & ~CALLBACK_DO_FLUID_SIMULATION);
}

Vector VRnVehicleSystemAirboat::LocalToWorldDirection( const Vector& direction ) const
{
	Vector result;
	body->LocalToWorldVector(&result,direction);
	return result;
}

Vector VRnVehicleSystemAirboat::GetForwardWS() const
{
	return LocalToWorldDirection(Vector(0,1,0));
}

bool VRnVehicleSystemAirboat::PostRaycasts( Impact_t* impacts )
{
	RnBody* b = body->body;
	bool valid = true;
	for ( int i = 0; i < count; ++i )
	{
		Impact_t& p = impacts[i];
		if ( p.hit )
		{
			p.distance = (p.point-p.start).Length();
			p.normalScale = 1.1f/(std::fabs(DotProduct(p.normal,p.direction))+0.1f);
		}
		else
		{
			p.distance = p.length;
			p.normal = -p.direction;
			p.normalScale = 1;
		}

		p.point = p.start + p.direction*p.distance;
		Vector offset = p.point - VrnToSource::Unitless(b->worldMassCenter);
		p.pointVelocity = VrnToSource::Unitless(b->linearVelocity)
			+ CrossProduct(VrnToSource::Unitless(b->angularVelocity),offset);

		float angle = i < 2 ? steering : 0.f;
		Vector side = LocalToWorldDirection(Vector(std::cos(angle),-std::sin(angle),0));
		side -= p.normal*DotProduct(side,p.normal);
		valid &= VRnMath::Normalize(side) >= 1e-6f;
	}

	return valid;
}

void VRnVehicleSystemAirboat::ApplyLocalDrag( const Vector& drag, float scale )
{
	PushCenter(LocalToWorldDirection((-localVelocity*drag)*scale));
}

void VRnVehicleSystemAirboat::DoSimulationTurbine( float dt )
{
	float thrust = acceleration;
	if ( weakJump || (airborne && thrust < 0) )
		thrust *= 0.5f;

	Vector forward = GetForwardWS();
	if ( forward.z > 0.5f && thrust > 0 )
		thrust *= 1-forward.z;
	else if ( forward.z < -0.5f && thrust < 0 )
		thrust *= 1+forward.z;

	PushCenter(forward*(thrust*mass*dt));
}

Vector VRnVehicleSystemAirboat::WorldToLocalDirection( const Vector& direction ) const
{
	Vector result;
	body->WorldToLocalVector(&result,direction);
	return result;
}

void VRnVehicleSystemAirboat::DoSimulationKeepUpright( UprightAxis_t axis, float stiffness, float damping, float limit, float threshold, float& previous, float dt )
{
	Vector up = WorldToLocalDirection(Vector(0,0,1));
	if ( axis == Pitch )
		up.x = targetUp.x;
	else
		up.z = targetUp.z;

	VRnMath::Normalize(up);
	Vector correction = CrossProduct(targetUp,up);
	float sine = VRnMath::Normalize(correction);
	float angle = std::atan2(sine,DotProduct(targetUp,up));
	if ( airborne && angle >= threshold )
	{
		float impulse = ((angle-previous)*damping/dt + stiffness*angle)*mass;
		RotPush(correction*std::clamp(impulse,-limit*mass,limit*mass));
	}

	previous = angle;
}

bool VRnVehicleSystemAirboat::GetWheelContactPoint( int index, Vector* point, int* material ) const
{
	if ( point )
	{
		if ( CPhysicsObject* wheel = GetWheel(index) )
			wheel->GetPosition(point,nullptr);
		else
			point->Init();
	}

	if ( material && (index < 0 || index >= count) )
		*material = 0;

	return false;
}

void VRnVehicleSystemAirboat::GetDebugData( vehicle_debugcarsystem_t& data ) const
{
	std::memset(&data,0,sizeof(data));
	for ( int i = 0; i < count; ++i )
	{
		const DebugRay& ray = rays[i];
		data.vecWheelRaycasts[i][0] = ray.start;
		data.vecWheelRaycasts[i][1] = ray.end;
		data.vecWheelRaycastImpacts[i] = ray.start + (ray.end-ray.start)*ray.fraction;
		if ( wheels[i] )
			wheels[i]->GetPosition(&data.vecWheelPos[i],nullptr);
	}
}

float VRnVehicleSystemAirboat::GetBodySpeed() const
{
	if ( !body )
		return 0;

	Vector velocity, forward;
	body->GetVelocity(&velocity,nullptr);
	body->LocalToWorldVector(&forward,Vector(0,1,0));
	return DotProduct(velocity,forward);
}

void VRnVehicleSystemAirboat::DoSteering( float angle, bool analog )
{
	if ( angle != steering )
	{
		analogSteering = analog;
		steering = angle;
		if ( body )
			body->Wake();
	}
}

void VRnVehicleSystemAirboat::SetWheelTorque( int index, float torque )
{
	if ( body && index >= 0 && index < count && torque != 0 )
		body->Wake();
}

bool VRnVehicleSystemAirboat::UpdateGravityScale()
{
	Vector g;
	environment->GetGravity(&g);
	float magnitude = g.Length();
	bool fixed = fixedGravity.GetBool();
	gravity = fixed ? standardGravity : magnitude;
	float scale = fixed && magnitude >= 1 ? std::max(0.0001f,gravity/magnitude) : 1.f;
	RnBody* b = body->body;
	if ( b->GetGravityScale() != 0 && b->GetGravityScale() != scale )
		b->SetGravityScale(scale,false);

	return !fixed || magnitude >= 1;
}

float VRnVehicleSystemAirboat::ComputeFrontPontoonWaveNoise( int index, float ratio ) const
{
	constexpr float low = 0.01f * MetresToInches, high = 0.03f * MetresToInches;
	float amplitude = low + (high - low)*std::clamp(1-ratio,0.f,1.f);
	float phase = ratio < 0.3f ? index*1.5f : 0.f;
	return std::sin((environment->GetSimulationTime()+phase)*1.5f)*amplitude;
}

void VRnVehicleSystemAirboat::PreRaycasts( Impact_t* impacts, Ray_t* casts )
{
	Vector g;
	environment->GetGravity(&g);
	Vector down = LocalToWorldDirection(Vector(0,0,g.z > 0 ? 1 : -1));
	float ratio = std::clamp(speed/(15 * MetresToInches),0.f,1.f);
	float lift = std::clamp(localVelocity.y/(10 * MetresToInches),0.f,1.f);
	if ( acceleration == 0 )
		lift *= 0.5f;

	int wetFront = 0;
	for ( int i = 0; i < count; ++i )
	{
		Impact_t& p = impacts[i];
		body->LocalToWorld(&p.start,pontoons[i].tracePosition);
		p.submerged = trace && trace->VehiclePointInWater(p.start);
		p.direction = p.submerged ? -down : down;
		p.length = 0.35f * MetresToInches;
		Vector end = p.start + p.direction*p.length;
		if ( trace && trace->VehiclePointInWater(end) )
		{
			p.length = 0.1f * MetresToInches;
			if ( i < 2 )
			{
				// A single wet front pontoon keeps the original cast endpoint.
				++wetFront;
				p.length += ComputeFrontPontoonWaveNoise(i,ratio);
			}
			else
			{
				end = p.start + p.direction*p.length;
			}
		}

		casts[i].Init(p.start,end,vec3_origin,vec3_origin);
	}

	if ( wetFront == 2 )
	{
		for ( int i = 0; i < 2; ++i )
		{
			Impact_t& p = impacts[i];
			p.length = 0.1f * MetresToInches + lift*(0.25f * MetresToInches) + ComputeFrontPontoonWaveNoise(i,ratio);
			casts[i].Init(p.start,p.start+p.direction*p.length,vec3_origin,vec3_origin);
		}
	}
}

float VRnVehicleSystemAirboat::GetWaterDepth( const Vector& start ) const
{
	Ray_t ray;
	ray.Init(start,start+Vector(0,0,1000),vec3_origin,vec3_origin);
	trace_t result;
	result.fractionleftsolid = 0;
	trace->VehicleTraceRayWithWater(ray,body->GetGameData(),&result);
	return result.fractionleftsolid*1000;
}

void VRnVehicleSystemAirboat::DoRaycasts( Impact_t* impacts )
{
	Ray_t casts[4];
	PreRaycasts(impacts,casts);
	for ( int i = 0; i < count; ++i )
	{
		Impact_t& p = impacts[i];
		trace_t result;
		result.fraction = 1;
		if ( p.submerged )
		{
			trace->VehicleTraceRay(casts[i],body->GetGameData(),&result);
			p.depth = GetWaterDepth(p.start);
		}
		else if ( trace )
		{
			trace->VehicleTraceRayWithWater(casts[i],body->GetGameData(),&result);
		}

		rays[i] = {p.start,p.start+casts[i].m_Delta,result.fraction};
		p.hit = result.fraction != 1;
		if ( !p.hit )
			continue;

		p.depth = 0;
		p.water = (result.contents & MASK_WATER) != 0;
		p.point = result.endpos;
		p.normal = result.plane.normal;
		p.material = result.surface.surfaceProps;
		surfacedata_t* surface = s_SurfaceProps.SurfacePropCount()
			? s_SurfaceProps.GetSurfaceData(p.material)
			: nullptr;

		p.friction = surface ? surface->physics.friction : 0;
	}
}

void VRnVehicleSystemAirboat::PerformFrictionNotification( float loss, float dt, int material, IPhysicsCollisionData* data )
{
	IPhysicsCollisionEvent* events = environment->contactListener.events;
	if ( events && (body->GetCallbackFlags() & CALLBACK_GLOBAL_FRICTION) )
	{
		float energy = loss*(dt/body->GetMass());
		if ( energy > 0.05f )
			events->Friction(body,energy,body->GetMaterialIndex(),material,data);
	}
}

void VRnVehicleSystemAirboat::DoSimulationDrag( const Impact_t* impacts, float dt )
{
	CAirboatFrictionData data;
	data.velocity = velocity;
	bool water = false;
	int contacts = 0, bestCount = 0, material = -1;
	float friction = 0;
	for ( int i = 0; i < count; ++i )
	{
		const Impact_t& p = impacts[i];
		if ( !p.hit )
			continue;

		if ( p.water )
		{
			water = true;
			continue;
		}

		++contacts;
		friction += p.friction;
		data.point += p.point;
		data.normal += p.normal;
		int matches = 0;
		for ( int j = 0; j <= i; ++j )
		{
			if ( impacts[j].hit && !impacts[j].water && impacts[j].material == p.material )
				++matches;
		}

		if ( matches > bestCount )
		{
			bestCount = matches;
			material = p.material;
		}
	}

	if ( water )
		ApplyLocalDrag(waterDrag,speed*mass*dt);

	if ( contacts && speed > 0 )
	{
		data.point /= contacts;
		data.normal /= contacts;
		VRnMath::Normalize(data.normal);
		float scale = mass*gravity*0.6f*(friction/contacts)/speed;
		float energy = body->GetEnergy();
		ApplyLocalDrag(groundDrag,scale*dt);
		PerformFrictionNotification(energy-body->GetEnergy(),dt,material,&data);
	}
}

void VRnVehicleSystemAirboat::OnPreSimulate( float dt )
{
	if ( !body || !(dt > 0) )
		return;

	bool useGravity = UpdateGravityScale();
	if ( body->body->asleep || !body->IsMotionEnabled() )
		return;

	mass = body->GetMass();
	body->GetVelocity(&velocity,nullptr);
	speed = velocity.Length();
	localVelocity = WorldToLocalDirection(velocity);
	if ( !useGravity )
		PushCenter(Vector(0,0,-standardGravity*mass*dt));

	Impact_t impacts[4];
	DoRaycasts(impacts);
	if ( !PostRaycasts(impacts) )
		return;

	UpdateAirborneState(impacts);
	DoSimulationPontoons(impacts,dt);
	DoSimulationDrag(impacts,dt);
	DoSimulationTurbine(dt);
	DoSimulationSteering(dt);
	constexpr float pitchDamping = 62.000118f; // Approximately ToSquareInches(0.04f).
	constexpr float pitchLimit = ToSquareInches(1.5f * SourceToVrn::RadiansPerDegree);
	constexpr float rollLimit = ToSquareInches(2 * SourceToVrn::RadiansPerDegree);
	if ( !weakJump )
		DoSimulationKeepUpright(Pitch,ToSquareInches(0.1f),pitchDamping,pitchLimit,0,pitchError,dt);

	DoSimulationKeepUpright(Roll,ToSquareInches(0.2f),ToSquareInches(0.3f),rollLimit,
	                        10 * SourceToVrn::RadiansPerDegree,rollError,dt);

	QAngle angles;
	body->GetPosition(nullptr,&angles);
	for ( int i = 0; i < count; ++i )
	{
		if ( !wheels[i] )
			continue;

		Vector position;
		body->LocalToWorld(&position,pontoons[i].tracePosition);
		wheels[i]->SetPosition(position,angles,true);
	}

	if ( airboatDebug.GetBool() )
		DrawDebug();
}

bool IVRnVehicleSystem::WantsGravityFirst() const
{
	return true;
}

bool VRnVehicleSystemAirboat::IsValid() const
{
	return body != nullptr;
}

void VRnVehicleSystemAirboat::OnPostSimulate( float dt )
{
}

int VRnVehicleSystemAirboat::GetWheelCount() const
{
	return count;
}

bool VRnVehicleSystemAirboat::IsWheelInContact( int index ) const
{
	return false;
}

float VRnVehicleSystemAirboat::GetWheelAngularVelocity( int index ) const
{
	return 0;
}

void VRnVehicleSystemAirboat::SetHandbrake( bool enabled )
{
}

void VRnVehicleSystemAirboat::SetPowerslide( float left, float right )
{
}

void VRnVehicleSystemAirboat::ActivateBooster( float force, float duration, float delay )
{
}

void VRnVehicleSystemAirboat::UpdateBooster( float dt )
{
}

float VRnVehicleSystemAirboat::GetBoosterDelay() const
{
	return 0;
}

float VRnVehicleSystemAirboat::GetBoosterTimeToGo() const
{
	return 0;
}

void VRnVehicleSystemAirboat::SetSpringLength( int index, float length )
{
}

void VRnVehicleSystemAirboat::SetWheelFriction( int index, float friction )
{
}

void VRnVehicleSystemAirboat::OnWheelMaterialChanged( int index )
{
}

void CAirboatFrictionData::GetSurfaceNormal( Vector& out )
{
	out = normal;
}

void CAirboatFrictionData::GetContactPoint( Vector& out )
{
	out = point;
}

void CAirboatFrictionData::GetContactSpeed( Vector& out )
{
	out = velocity;
}

void VRnVehicleSystemAirboat::SetWheelBrakeTorque( int index, float torque )
{
	if ( body && index >= 0 && index < count && torque != 0 )
		body->Wake();
}
