//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#pragma once
#include "vrn_vehicle_system.h"

class VRnVehicleSystemWheels final : public IVRnVehicleSystem
{
public:
	VRnVehicleSystemWheels( VRnVehicleSystemDesc const& source );
	~VRnVehicleSystemWheels() override;

	struct VRnWheelState
	{
		CPhysicsObject* object;
		class RnWheelJoint* joint;
		Vector position;
		int axle;
		float radius, maxSpin, stiffness, damping, compressionDamping, maxForce, effectiveMass;
		bool compressing, inContact, hadManifolds;
		float lastSeparation, torque, brakeTorque;
	};

	CPhysicsObject* GetWheel( int index ) const override;
	float GetBodySpeed() const override;
	void SetWheelTorque( int index, float torque ) override;
	void SetWheelBrakeTorque( int index, float torque ) override;
	void SetHandbrake( bool enabled ) override;
	void SetPowerslide( float left, float right ) override;
	void UpdateBooster( float dt ) override;
	void SetSpringLength( int index, float length ) override;
	void SetWheelFriction( int index, float friction ) override;
	void Shutdown() override;
	bool IsWheelInContact( int index ) const override;
	float GetWheelAngularVelocity( int index ) const override;
	void GetDebugData( vehicle_debugcarsystem_t& data ) const override;
	void DoSteering( float angle, bool analog ) override;
	void ActivateBooster( float force, float duration, float delay ) override;
	void ConfigureSuspension( VRnVehicleSystemWheels::VRnWheelState& wheel );
	float GetSuspensionCompression( VRnVehicleSystemWheels::VRnWheelState const& wheel ) const;
	float GetSuspensionVelocity( VRnVehicleSystemWheels::VRnWheelState const& wheel ) const;
	void UpdateDrivetrain();
	void UpdateClutch();
	void ApplyBodyForces( float dt );
	void OnPreSimulate( float dt ) override;
	Vector GetBodyAxis( int index ) const;
	Vector LocalToWorld( Vector const& point ) const;
	void DrawDebug() const override;
	void CreateWheel( int index, VRnVehicleSystemDesc const& desc );
	void DebugWheelContacts();
	void OnPostSimulate( float dt ) override;
	bool GetWheelContactPoint( int index, Vector* point, int* material ) const override;
	void OnWheelMaterialChanged( int index ) override;
	bool IsValid() const override;
	bool WantsGravityFirst() const override;
	int GetWheelCount() const override;
	void UpdateThrottle( float throttle ) override;
	float GetBoosterDelay() const override;
	float GetBoosterTimeToGo() const override;

	CPhysicsEnvironment* environment;
	RnWorld* world;
	CPhysicsObject* body;
	class RnVehicle* vehicle = nullptr;
	int count, axleCount, wheelsPerAxle;
	VRnWheelState wheels[VEHICLE_MAX_WHEEL_COUNT]{};
	struct
	{
		float drive, brake;
	} limits[VEHICLE_MAX_AXLE_COUNT]{};
	bool handbrake = false;
	float mass, counterTorqueFactor, tiltForceHeight, wheelbase = 40, steering = 0;
	float powerslide[2]{}, boostForce = 0, boostTime = 0, boostDelay = 0;
};
