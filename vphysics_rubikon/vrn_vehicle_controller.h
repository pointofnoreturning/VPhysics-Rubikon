//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#pragma once

#include "vrn_object.h"
#include "vrn_controller.h"
#include "vrn_vehicle_system.h"

#include "vphysics/vehicles.h"

class CPhysicsEnvironment;
class CPhysicsObject;

// The save record and live controller share this layout.
struct VRnVehicleState
{
	int m_wheelCount;
	vehicleparams_t m_vehicleData;
	vehicle_operatingparams_t m_currentState;
	float m_maxWheelRadius, m_bodyMass, m_totalWheelMass, m_gravityLength, m_torqueScale;
	IPhysicsObject* m_pWheels[VEHICLE_MAX_WHEEL_COUNT];
	Vector m_wheelPosition_Bs[VEHICLE_MAX_WHEEL_COUNT], m_tracePosition_Bs[VEHICLE_MAX_WHEEL_COUNT];
	int m_vehicleFlags, m_nTireType;
	unsigned m_nVehicleType;
	bool m_bTraceData, m_bOccupied, m_bEngineDisable;
	Vector m_flVelocity;
};

// Base class so that the body reference comes before the state.
struct VRnVehicleBodyRef
{
	CPhysicsObject* m_pCarBody;
};

class vphysics_save_cvehiclecontroller_t : public VRnVehicleBodyRef, public VRnVehicleState
{
public:
	DECLARE_SIMPLE_DATADESC();
};

class CPhysicsVehicleController final : public IPhysicsVehicleController, public IVRnPhysicsController, public IVRnListenerAttachment
{
public:
	CPhysicsVehicleController( CPhysicsEnvironment* env, IPhysicsGameTrace* trace, vphysics_save_cvehiclecontroller_t const& saved );
	CPhysicsVehicleController( CPhysicsEnvironment* env, CPhysicsObject* object, vehicleparams_t const& params, unsigned int type, IPhysicsGameTrace* trace );
	~CPhysicsVehicleController() override;

	void	Update( float dt, vehicle_controlparams_t& controls ) override;
	const vehicle_operatingparams_t&	GetOperatingParams() override;
	const vehicleparams_t&				GetVehicleParams() override;
	vehicleparams_t&					GetVehicleParamsForChange() override;
	float	UpdateBooster( float dt ) override;
	int		GetWheelCount() override;
	IPhysicsObject*	GetWheel( int index ) override;
	bool	GetWheelContactPoint( int index, Vector* pContactPoint, int* pSurfaceProps ) override;
	void	SetSpringLength( int wheelIndex, float length ) override;
	void	SetWheelFriction( int wheelIndex, float friction ) override;

	void	OnVehicleEnter() override;
	void	OnVehicleExit() override;

	void	SetEngineDisabled( bool bDisable ) override;
	bool	IsEngineDisabled() override;

	void	GetCarSystemDebugData( vehicle_debugcarsystem_t& debugCarSystem ) override;
	void	VehicleDataReload() override;

	void OnPreSimulate( float dt ) override;
	void OnPostSimulate( float dt ) override;
	void ResetState();
	void InitVehicleData( vehicleparams_t const& params );
	void CreateTraceData( int index, vehicle_axleparams_t const& axle );
	bool IsBoosting();
	bool UpdateEngineTurboStart( vehicle_controlparams_t const& input, float dt );
	void UpdateEngineTurboFinish();
	void UpdateHandbrake( vehicle_controlparams_t const& input, float throttle, bool handbrake, bool slide );
	float CalcSteering( float dt, float mph, float steering, bool analog );
	void UpdateSteering( vehicle_controlparams_t const& input, float dt, float mph );
	void CalcEngineTransmission( float throttle );
	void CalcEngine( float throttle, float brake, bool handbrake, float steering, bool turbo );
	void UpdateEngine( vehicle_controlparams_t const& input, float dt, float throttle, float brake, bool handbrake, bool slide );
	void ShutdownCarSystem();
	void OnVRnObjectDetached( CPhysicsObject* object, bool destroyed ) override;
	CPhysicsObject* CreateWheel( int index, vehicle_axleparams_t const& axle );
	void CreateVehicleSystem();
	void InitCarSystem( CPhysicsObject* object );
	void SetTireMaterial( int axle, int material );
	void UpdatePowerslide( vehicle_controlparams_t const& input, bool slide, float mph );
	void UpdateSkidding( bool handbrake );
	void WriteToTemplate( vphysics_save_cvehiclecontroller_t& saved );
	void ClampAngularVelocity();
	int GetPriority() const override;
	bool WantsGravityFirst() const override;

	CPhysicsEnvironment* environment = nullptr;
	IPhysicsGameTrace* gameTrace = nullptr;
	IVRnVehicleSystem* system = nullptr;
	CVRnTrackedObject body;
	VRnVehicleState state{};
};

IVRnVehicleSystem* CreateVehicleSystem( unsigned int type, VRnVehicleSystemDesc const& desc );
