//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#include "vrn_vehicle_controller.h"
#include "vrn_util.h"
#include "vrn_environment.h"
#include "vrn_vehicle_system_wheels.h"
#include "vrn_vehicle_system_airboat.h"

#include <algorithm>
#include <cmath>
#include "tier1/strtools.h"

constexpr float speedScale = 17.6f; // mph to inches per second
constexpr int torqueCleared = 1, handbrakeApplied = 2;

static int AxleCount( const vehicleparams_t& data )
{
	return std::clamp(data.axleCount,0,VEHICLE_MAX_AXLE_COUNT);
}

void CPhysicsVehicleController::Update( float dt, vehicle_controlparams_t& controls )
{
	if ( !system )
		return;

	vehicle_controlparams_t input = controls;
	state.m_currentState.speed = system->GetBodySpeed();
	const float mph = std::fabs(state.m_currentState.speed/speedScale);
	const bool slide = input.handbrake && mph > 18;
	float throttle = input.handbrake ? 0 : input.throttle;
	float brake = input.brake;
	if ( IsBoosting() )
	{
		input.boost = 1;
		throttle = throttle < 0 ? -1 : 1;
	}
	else if ( !input.handbrake && throttle == 0 && brake == 0 )
	{
		brake = 0.1f;
	}

	UpdateSteering(input,dt,mph);
	UpdatePowerslide(input,slide,mph);
	UpdateEngine(input,dt,throttle,brake,input.handbrake,slide);
	UpdateHandbrake(input,throttle,input.handbrake,slide);
	UpdateSkidding(input.handbrake);
	ClampAngularVelocity();
}

const vehicle_operatingparams_t& CPhysicsVehicleController::GetOperatingParams()
{
	return state.m_currentState;
}

const vehicleparams_t& CPhysicsVehicleController::GetVehicleParams()
{
	return state.m_vehicleData;
}

vehicleparams_t& CPhysicsVehicleController::GetVehicleParamsForChange()
{
	return state.m_vehicleData;
}

float CPhysicsVehicleController::UpdateBooster( float dt )
{
	if ( !system )
		return 0;

	system->UpdateBooster(dt);
	state.m_currentState.boostDelay = system->GetBoosterDelay();
	return state.m_currentState.boostDelay;
}

int CPhysicsVehicleController::GetWheelCount()
{
	return state.m_wheelCount;
}

IPhysicsObject* CPhysicsVehicleController::GetWheel( int index )
{
	return system && index >= 0 && index < state.m_wheelCount ? system->GetWheel(index) : nullptr;
}

bool CPhysicsVehicleController::GetWheelContactPoint( int index, Vector* pContactPoint, int* pSurfaceProps )
{
	if ( pContactPoint )
		pContactPoint->Init();

	if ( pSurfaceProps )
		*pSurfaceProps = 0;

	return system && index >= 0 && index < state.m_wheelCount &&
		system->GetWheelContactPoint(index,pContactPoint,pSurfaceProps);
}

void CPhysicsVehicleController::SetSpringLength( int wheelIndex, float length )
{
	if ( system )
		system->SetSpringLength(wheelIndex,length);
}

void CPhysicsVehicleController::SetWheelFriction( int wheelIndex, float friction )
{
	if ( system )
		system->SetWheelFriction(wheelIndex,friction);
}

void CPhysicsVehicleController::OnVehicleEnter()
{
	state.m_bOccupied = true;
	if ( state.m_nVehicleType == VEHICLE_TYPE_AIRBOAT_RAYCAST && body.object )
	{
		float damping = 0;
		body.object->SetDamping(&damping,&damping);
	}
}

void CPhysicsVehicleController::OnVehicleExit()
{
	state.m_bOccupied = false;
	const vehicleparams_t& data = state.m_vehicleData;
	if ( data.steering.isSkidAllowed && system )
	{
		for ( int i = 0; i < AxleCount(data); ++i )
		{
			if ( state.m_nTireType != VEHICLE_TIRE_NORMAL )
				SetTireMaterial(i,data.axles[i].wheels.materialIndex);

			for ( int j = 0; j < std::min(data.wheelsPerAxle,VEHICLE_MAX_WHEEL_COUNT); ++j )
				system->SetHandbrake(true);
		}

		state.m_nTireType = VEHICLE_TIRE_NORMAL;
		state.m_currentState.skidSpeed = 0;
	}

	if ( state.m_nVehicleType == VEHICLE_TYPE_AIRBOAT_RAYCAST && body.object )
	{
		float damping = 1;
		body.object->SetDamping(&damping,&damping);
	}

	state.m_bEngineDisable = false;
}

void CPhysicsVehicleController::SetEngineDisabled( bool bDisable )
{
	state.m_bEngineDisable = bDisable;
}

bool CPhysicsVehicleController::IsEngineDisabled()
{
	return state.m_bEngineDisable;
}

void CPhysicsVehicleController::GetCarSystemDebugData( vehicle_debugcarsystem_t& debugCarSystem )
{
	if ( system )
		system->GetDebugData(debugCarSystem);
	else
		V_memset(&debugCarSystem,0,sizeof(debugCarSystem));
}

void CPhysicsVehicleController::VehicleDataReload()
{
	InitVehicleData(state.m_vehicleData);
}

void CPhysicsVehicleController::OnPreSimulate( float dt )
{
	if ( system )
		system->OnPreSimulate(dt);
}

void CPhysicsVehicleController::OnPostSimulate( float dt )
{
	if ( system )
		system->OnPostSimulate(dt);
}

IVRnVehicleSystem* CreateVehicleSystem( unsigned int type, VRnVehicleSystemDesc const& desc )
{
	switch ( type )
	{
		case VEHICLE_TYPE_AIRBOAT_RAYCAST:
			return new VRnVehicleSystemAirboat(desc);
		case VEHICLE_TYPE_CAR_RAYCAST:
			Warning("VRnPhysicsVehicleController: Vehicle type '%s' is not supported, using '%s' instead.\n",
				"Car Raycast", "Car Wheels" );
			[[fallthrough]];
		case VEHICLE_TYPE_CAR_WHEELS:
			return new VRnVehicleSystemWheels(desc);
		default:
			Warning("VRnPhysicsVehicleController: Vehicle type '%s' (%u) is not supported, the vehicle will not be simulated.\n",
				type == VEHICLE_TYPE_JETSKI_RAYCAST ? "Jetski Raycast" : "Unknown",type);
			return nullptr;
	}
}

void CPhysicsVehicleController::ResetState()
{
	// The constructor resets the torque normalization computed by InitVehicleData.
	body.SetObject(nullptr);
	const unsigned int type = state.m_nVehicleType;
	const vehicleparams_t data = state.m_vehicleData;
	state = {};
	state.m_vehicleData = data;
	state.m_nVehicleType = type;
	state.m_bTraceData = type == VEHICLE_TYPE_AIRBOAT_RAYCAST;
	state.m_torqueScale = 1;
	state.m_flVelocity.Init();
	for ( Vector& position : state.m_wheelPosition_Bs )
		position.Init();

	for ( Vector& position : state.m_tracePosition_Bs )
		position.Init();
}

void CPhysicsVehicleController::InitVehicleData( vehicleparams_t const& params )
{
	state.m_vehicleData = params;
	float sum = 0;
	for ( int i = 0; i < AxleCount(params); ++i )
		sum += params.axles[i].torqueFactor;

	state.m_torqueScale = sum > 0 ? 1/sum : 1;
	vehicle_engineparams_t& engine = state.m_vehicleData.engine;
	engine.maxSpeed *= speedScale;
	engine.maxRevSpeed *= speedScale;
	engine.boostMaxSpeed *= speedScale;
}

void CPhysicsVehicleController::CreateTraceData( int index, vehicle_axleparams_t const& axle )
{
	if ( index >= 0 && index < VEHICLE_MAX_WHEEL_COUNT )
	{
		state.m_tracePosition_Bs[index] = axle.raytraceCenterOffset +
			(index & 1 ? axle.raytraceOffset : -axle.raytraceOffset);
	}
}

bool CPhysicsVehicleController::IsBoosting()
{
	return system && system->GetBoosterTimeToGo() > 0;
}

bool CPhysicsVehicleController::UpdateEngineTurboStart( vehicle_controlparams_t const& input, float dt )
{
	const vehicle_engineparams_t& engine = state.m_vehicleData.engine;
	const bool turbo = input.boost > 0 && engine.torqueBoost;
	if ( input.boost > 0 )
	{
		system->ActivateBooster(turbo ? 0 : input.boost*engine.boostForce,engine.boostDuration,engine.boostDelay);
	}

	UpdateBooster(dt);
	state.m_currentState.isTorqueBoosting = turbo;
	return turbo;
}

void CPhysicsVehicleController::UpdateEngineTurboFinish()
{
	const vehicle_engineparams_t& engine = state.m_vehicleData.engine;
	const float total = engine.boostDuration + engine.boostDelay;
	vehicle_operatingparams_t& op = state.m_currentState;
	if ( total > 0 )
		op.boostTimeLeft = op.boostDelay <= 0 ? 100 : int(100 - op.boostDelay/total*100);
}

void CPhysicsVehicleController::UpdateHandbrake( vehicle_controlparams_t const& input, float throttle, bool handbrake, bool slide )
{
	const float speed = state.m_currentState.speed = system->GetBodySpeed();
	if ( !slide && ((throttle < 0 && speed > 5) || (throttle > 0 && speed < -5)) )
		handbrake = true;

	if ( bool(state.m_vehicleFlags & handbrakeApplied) == handbrake )
		return;

	state.m_vehicleFlags ^= handbrakeApplied;
	for ( int i = 0; i < state.m_wheelCount; ++i )
		system->SetHandbrake(handbrake);
}

float CPhysicsVehicleController::CalcSteering( float dt, float mph, float steering, bool analog )
{
	const vehicle_steeringparams_t& s = state.m_vehicleData.steering;
	const vehicle_engineparams_t& e = state.m_vehicleData.engine;
	float limit = s.degreesSlow + (s.degreesFast-s.degreesSlow)*VRnMath::Fraction(mph,s.speedSlow,s.speedFast);
	const float speed = mph*speedScale;
	if ( speed > e.maxSpeed )
	{
		limit = s.degreesFast + (s.degreesBoost-s.degreesFast)*VRnMath::Fraction(speed,e.maxSpeed,e.boostMaxSpeed);
	}

	if ( s.steeringExponent == 0 )
		return limit*steering;

	const float sign = steering < 0 ? -1.f : 1.f;
	if ( analog )
		return std::min(std::max(sign*steering*steering*s.degreesSlow,-limit),limit);

	return sign*std::pow(std::fabs(steering),s.steeringExponent)*limit;
}

void CPhysicsVehicleController::UpdateSteering( vehicle_controlparams_t const& input, float dt, float mph )
{
	float angle = CalcSteering(dt,mph,input.steering,input.bAnalogSteering);
	system->DoSteering(DEG2RAD(angle),input.bAnalogSteering);
	state.m_currentState.steeringAngle = angle;
}

void CPhysicsVehicleController::CalcEngineTransmission( float throttle )
{
	const vehicle_engineparams_t& e = state.m_vehicleData.engine;
	if ( !e.isAutoTransmission || state.m_wheelCount <= 0 )
		return;

	float spin = 0;
	for ( int i = 0; i < state.m_wheelCount; ++i )
		spin += std::fabs(system->GetWheelAngularVelocity(i));

	float revs = ((1 / RnGeometryMath::TwoPi)/state.m_wheelCount)*spin*e.axleRatio;
	vehicle_operatingparams_t& op = state.m_currentState;
	int last = std::clamp(e.gearCount,1,VEHICLE_MAX_GEAR_COUNT)-1;
	op.gear = std::clamp(op.gear,0,last);
	auto rpm = [&]
	{
		return e.gearRatio[op.gear]*revs*60;
	};

	while ( throttle > 0 && rpm() > e.shiftUpRPM && op.gear < last )
		++op.gear;

	while ( rpm() < e.shiftDownRPM && op.gear > 0 )
		--op.gear;

	op.engineRPM = rpm();
}

void CPhysicsVehicleController::CalcEngine( float throttle, float brake, bool handbrake, float steering, bool turbo )
{
	CalcEngineTransmission(throttle);
	const vehicleparams_t& data = state.m_vehicleData;
	const vehicle_engineparams_t& e = data.engine;
	const vehicle_operatingparams_t& op = state.m_currentState;
	const float speed = std::fabs(op.speed);
	const float limit = std::max(1.f,turbo ? e.boostMaxSpeed : e.maxSpeed);
	if ( throttle > 0 && speed > limit )
	{
		if ( speed/limit > e.autobrakeSpeedGain )
		{
			throttle = 0;
			brake = op.wheelsInContact ? (speed/limit-1)*e.autobrakeSpeedFactor : 0;
		}
		else
		{
			throttle *= 0.1f;
		}
	}
	else if ( !turbo && throttle < 0 && speed > e.maxRevSpeed )
	{
		throttle *= 0.1f;
	}

	if ( throttle == 0 && brake == 0 )
	{
		if ( !(state.m_vehicleFlags & torqueCleared) )
		{
			state.m_vehicleFlags |= torqueCleared;
			for ( int i = 0; i < state.m_wheelCount; ++i )
			{
				system->SetWheelTorque(i,0);
				system->SetWheelBrakeTorque(i,0);
			}
		}
	}
	else
	{
		state.m_vehicleFlags &= ~torqueCleared;
		float torque = 0;
		if ( throttle != 0 && e.maxRPM > 0 && state.m_maxWheelRadius > 0 && e.maxRPM > op.engineRPM )
		{
			const int gear = std::clamp(op.gear,0,VEHICLE_MAX_GEAR_COUNT-1);
			torque = throttle*e.horsepower*69285144.f*e.gearRatio[gear]*e.axleRatio /
				(state.m_maxWheelRadius*e.maxRPM*RnGeometryMath::TwoPi);
		}

		const float force = (state.m_bodyMass+state.m_totalWheelMass)*(brake*state.m_gravityLength);
		int wheel = 0;
		for ( int i = 0; i < AxleCount(data); ++i )
		{
			const vehicle_axleparams_t& axle = data.axles[i];
			float scale = 0.5f;
			if ( throttle != 0 && turbo && IsBoosting() )
			{
				float gain = 0.1f + 0.9f*VRnMath::Fraction(speed,0,e.maxSpeed);
				scale = std::max(scale,gain*e.boostForce*(1-std::fabs(steering)*0.95f));
			}

			float drive = scale*torque*(axle.torqueFactor*state.m_torqueScale)*axle.wheels.radius;
			float stop = (op.speed < 0 ? 0.5f : -0.5f)*force*axle.brakeFactor*axle.wheels.radius;
			for ( int j = 0; j < data.wheelsPerAxle && wheel < state.m_wheelCount; ++j, ++wheel )
			{
				system->SetWheelTorque(wheel,drive);
				system->SetWheelBrakeTorque(wheel,throttle == 0 ? stop : 0);
			}
		}
	}

	system->UpdateThrottle(throttle);
}

void CPhysicsVehicleController::UpdateEngine( vehicle_controlparams_t const& input, float dt, float throttle, float brake, bool handbrake, bool slide )
{
	bool turbo = UpdateEngineTurboStart(input,dt);
	CalcEngine(throttle,brake,handbrake,input.steering,turbo);
	UpdateEngineTurboFinish();
}

void CPhysicsVehicleController::ShutdownCarSystem()
{
	delete system;
	system = nullptr;
	for ( int i = 0; i < state.m_wheelCount; ++i )
	{
		if ( IPhysicsObject* wheel = state.m_pWheels[i] )
		{
			state.m_pWheels[i] = nullptr;
			environment->DestroyObject(wheel);
		}
	}
}

CPhysicsVehicleController::~CPhysicsVehicleController()
{
	ShutdownCarSystem();
}

void CPhysicsVehicleController::OnVRnObjectDetached( CPhysicsObject*, bool )
{
	ShutdownCarSystem();
}

CPhysicsObject* CPhysicsVehicleController::CreateWheel( int index, vehicle_axleparams_t const& axle )
{
	if ( index < 0 || index >= VEHICLE_MAX_WHEEL_COUNT )
		return nullptr;

	Vector position;
	QAngle angles;
	body.object->GetPosition(&position,&angles);
	matrix3x4_t transform;
	AngleMatrix(angles,position,transform);
	Vector& local = state.m_wheelPosition_Bs[index];
	local = axle.offset + (index & 1 ? axle.wheelOffset : -axle.wheelOffset);
	VectorTransform(local,transform,position);
	IPhysicsObject*& wheel = state.m_pWheels[index];
	if ( wheel )
	{
		wheel->SetPosition(position,angles,true);
	}
	else
	{
		const vehicle_wheelparams_t& w = axle.wheels;
		objectparams_t params{};
		params.mass = w.mass;
		params.inertia = w.inertia;
		params.damping = w.damping;
		params.rotdamping = w.rotdamping;
		params.enableCollisions = true;
		params.pGameData = body.object->GetGameData();
		params.pName = "VehicleWheel";
		params.volume = w.radius*w.radius*w.radius*(4 * RnGeometryMath::Pi / 3);
		wheel = environment->CreateSphereObject(w.radius,w.materialIndex,position,angles,&params,false);
		if ( !wheel )
			return nullptr;

		wheel->Wake();
		wheel->SetCallbackFlags(CALLBACK_IS_VEHICLE_WHEEL);
		wheel->SetGameFlags(body.object->GetGameFlags());
	}

	return static_cast<CPhysicsObject*>(wheel);
}

void CPhysicsVehicleController::CreateVehicleSystem()
{
	state.m_maxWheelRadius = state.m_totalWheelMass = 0;
	vehicleparams_t& data = state.m_vehicleData;
	VRnVehicleSystemDesc desc{};
	desc.environment = environment;
	desc.gameTrace = gameTrace;
	desc.body = body.object;
	desc.params = &data;
	desc.wheelCount = state.m_wheelCount;
	desc.axleCount = AxleCount(data);
	desc.wheelsPerAxle = data.wheelsPerAxle;
	desc.bodyMass = state.m_bodyMass;
	desc.gravityLength = state.m_gravityLength;
	int index = 0;
	for ( int i = 0; i < desc.axleCount; ++i )
	{
		const vehicle_axleparams_t& axle = data.axles[i];
		for ( int j = 0; j < desc.wheelsPerAxle && index < desc.wheelCount; ++j, ++index )
		{
			desc.wheels[index] = CreateWheel(index,axle);
			if ( !desc.wheels[index] )
				continue;

			if ( state.m_bTraceData )
				CreateTraceData(index,axle);

			desc.positions[index] = state.m_wheelPosition_Bs[index];
			desc.traces[index] = state.m_tracePosition_Bs[index];
			state.m_totalWheelMass += axle.wheels.mass;
		}

		state.m_maxWheelRadius = std::max(state.m_maxWheelRadius,axle.wheels.radius);
	}

	desc.totalWheelMass = state.m_totalWheelMass;
	system = ::CreateVehicleSystem(state.m_nVehicleType,desc);
	if ( system && !system->IsValid() )
	{
		delete system;
		system = nullptr;
	}
}

CPhysicsVehicleController::CPhysicsVehicleController( CPhysicsEnvironment* env, IPhysicsGameTrace* trace, vphysics_save_cvehiclecontroller_t const& saved )
	: environment(env)
	, gameTrace(trace)
	, state(saved)
{
	state.m_wheelCount = std::clamp(state.m_wheelCount,0,VEHICLE_MAX_WHEEL_COUNT);
	Vector gravity;
	environment->GetGravity(&gravity);
	state.m_gravityLength = gravity.Length();
	body.attachment = this;
	body.SetObject(saved.m_pCarBody);
	if ( body.object )
	{
		CreateVehicleSystem();
		body.object->SetVelocity(&state.m_flVelocity,&vec3_origin);
	}
	else
	{
		DevWarning("VRnPhysicsVehicleController: Failed to restore the vehicle body, the vehicle will not be simulated.\n");
	}
}

void CPhysicsVehicleController::InitCarSystem( CPhysicsObject* object )
{
	if ( system )
		ShutdownCarSystem();

	body.SetObject(object);
	if ( !object )
		return;

	state.m_bodyMass = object->GetMass();
	Vector gravity;
	environment->GetGravity(&gravity);
	state.m_gravityLength = gravity.Length();
	vehicleparams_t& data = state.m_vehicleData;
	data.axleCount = AxleCount(data);
	state.m_wheelCount = data.axleCount*std::clamp(data.wheelsPerAxle,0,VEHICLE_MAX_WHEEL_COUNT);
	state.m_wheelCount = std::min(state.m_wheelCount,VEHICLE_MAX_WHEEL_COUNT);
	CreateVehicleSystem();
	if ( state.m_nVehicleType == VEHICLE_TYPE_AIRBOAT_RAYCAST )
	{
		float damping = 1;
		object->SetDamping(&damping,&damping);
	}
}

CPhysicsVehicleController::CPhysicsVehicleController( CPhysicsEnvironment* env, CPhysicsObject* object, vehicleparams_t const& params, unsigned int type, IPhysicsGameTrace* trace )
{
	environment = env;
	gameTrace = trace;
	body.attachment = this;
	state.m_nVehicleType = type;
	InitVehicleData(params);
	ResetState();
	InitCarSystem(object);
}

void CPhysicsVehicleController::SetTireMaterial( int axle, int material )
{
	int count = std::clamp(state.m_vehicleData.wheelsPerAxle,0,VEHICLE_MAX_WHEEL_COUNT);
	for ( int j = 0; j < count; ++j )
	{
		int i = axle*count+j;
		if ( i < state.m_wheelCount && state.m_pWheels[i] )
		{
			state.m_pWheels[i]->SetMaterialIndex(material);
			system->OnWheelMaterialChanged(i);
		}
	}
}

void CPhysicsVehicleController::UpdatePowerslide( vehicle_controlparams_t const& input, bool slide, float mph )
{
	const vehicleparams_t& data = state.m_vehicleData;
	const vehicle_steeringparams_t& s = data.steering;
	if ( !s.isSkidAllowed || !state.m_bOccupied )
		return;

	int type = VEHICLE_TIRE_NORMAL;
	if ( slide )
	{
		type = input.handbrakeLeft || input.handbrakeRight
			? VEHICLE_TIRE_POWERSLIDE
			: VEHICLE_TIRE_BRAKING;
	}

	if ( type != state.m_nTireType )
	{
		for ( int i = 0; i < AxleCount(data); ++i )
		{
			const vehicle_wheelparams_t& w = data.axles[i].wheels;
			int material = type == VEHICLE_TIRE_POWERSLIDE ? w.skidMaterialIndex :
				type == VEHICLE_TIRE_BRAKING ? w.brakeMaterialIndex : w.materialIndex;

			SetTireMaterial(i,material == -1 ? w.materialIndex : material);
		}

		state.m_nTireType = type;
	}

	float accel = 0;
	if ( slide && mph > 0 && input.handbrakeLeft != input.handbrakeRight )
	{
		accel = s.powerSlideAccel*VRnMath::Fraction(mph,s.speedSlow,s.speedFast);
		if ( !input.handbrakeLeft )
			accel = -accel;
	}

	system->SetPowerslide(accel,-accel);
}

void CPhysicsVehicleController::UpdateSkidding( bool handbrake )
{
	vehicle_operatingparams_t& op = state.m_currentState;
	op.skidSpeed = 0;
	op.skidMaterial = 0;
	op.wheelsNotInContact = 0;
	op.wheelsInContact = state.m_wheelCount;
	if ( !state.m_vehicleData.steering.isSkidAllowed )
		return;

	for ( int i = 0; i < state.m_wheelCount; ++i )
	{
		Vector point, velocity;
		int material;
		if ( !GetWheelContactPoint(i,&point,&material) || !state.m_pWheels[i] )
		{
			++op.wheelsNotInContact;
			--op.wheelsInContact;
			continue;
		}

		state.m_pWheels[i]->GetVelocityAtPoint(point,&velocity);
		float speed = velocity.Length();
		if ( speed > op.skidSpeed || op.skidSpeed <= 0 )
		{
			op.skidSpeed = speed;
			op.skidMaterial = material;
		}
	}

	if ( handbrake && std::fabs(op.speed) > 30 )
		op.skidSpeed = std::fabs(op.speed);
}

void CPhysicsVehicleController::WriteToTemplate( vphysics_save_cvehiclecontroller_t& saved )
{
	state.m_vehicleFlags &= ~handbrakeApplied;
	static_cast<VRnVehicleState&>(saved) = state;
	saved.m_pCarBody = body.object;
	saved.m_flVelocity = vec3_origin;
	if ( body.object )
		body.object->GetVelocity(&saved.m_flVelocity,nullptr);
}

void CPhysicsVehicleController::ClampAngularVelocity()
{
	AngularImpulse velocity;
	body.object->GetVelocity(nullptr,&velocity);
	const float limit = state.m_vehicleData.body.maxAngularVelocity;
	if ( limit > 0 && velocity.Length() > limit )
	{
		VectorNormalize(velocity);
		velocity *= limit;
		body.object->SetVelocityInstantaneous(nullptr,&velocity);
	}
}

int CPhysicsVehicleController::GetPriority() const
{
	return 410;
}

bool CPhysicsVehicleController::WantsGravityFirst() const
{
	return !system || system->WantsGravityFirst();
}
