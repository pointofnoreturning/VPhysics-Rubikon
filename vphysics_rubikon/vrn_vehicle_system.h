//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#pragma once

#include "vrn_object.h"
#include "vphysics/vehicles.h"

struct VRnVehicleSystemDesc
{
	CPhysicsEnvironment* environment;
	IPhysicsGameTrace* gameTrace;
	CPhysicsObject* body;
	vehicleparams_t* params;
	int wheelCount, axleCount, wheelsPerAxle;
	CPhysicsObject* wheels[VEHICLE_MAX_WHEEL_COUNT];
	Vector positions[VEHICLE_MAX_WHEEL_COUNT], traces[VEHICLE_MAX_WHEEL_COUNT];
	float bodyMass, totalWheelMass, gravityLength;
};

class IVRnVehicleSystem
{
public:
	virtual ~IVRnVehicleSystem() = default;
	virtual void Shutdown() = 0;
	virtual bool IsValid() const = 0;
	virtual void OnPreSimulate( float dt ) = 0;
	virtual void OnPostSimulate( float dt ) = 0;
	virtual bool WantsGravityFirst() const;
	virtual int GetWheelCount() const = 0;
	virtual CPhysicsObject* GetWheel( int index ) const = 0;
	virtual bool IsWheelInContact( int index ) const = 0;
	virtual bool GetWheelContactPoint( int index, Vector* point, int* material ) const = 0;
	virtual float GetWheelAngularVelocity( int index ) const = 0;
	virtual float GetBodySpeed() const = 0;
	virtual void DoSteering( float angle, bool analog ) = 0;
	virtual void SetWheelTorque( int index, float torque ) = 0;
	virtual void SetWheelBrakeTorque( int index, float torque ) = 0;
	virtual void SetHandbrake( bool enabled ) = 0;
	virtual void SetPowerslide( float left, float right ) = 0;
	virtual void UpdateThrottle( float throttle ) = 0;
	virtual void ActivateBooster( float force, float duration, float delay ) = 0;
	virtual void UpdateBooster( float dt ) = 0;
	virtual float GetBoosterDelay() const = 0;
	virtual float GetBoosterTimeToGo() const = 0;
	virtual void SetSpringLength( int index, float length ) = 0;
	virtual void SetWheelFriction( int index, float friction ) = 0;
	virtual void OnWheelMaterialChanged( int index ) = 0;
	virtual void GetDebugData( vehicle_debugcarsystem_t& data ) const = 0;
	virtual void DrawDebug() const = 0;
};
