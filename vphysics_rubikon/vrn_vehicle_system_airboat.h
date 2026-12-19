//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#pragma once
#include "vrn_vehicle_system.h"

class IPhysicsCollisionData;
struct Ray_t;

class VRnVehicleSystemAirboat final : public IVRnVehicleSystem
{
public:
	VRnVehicleSystemAirboat( VRnVehicleSystemDesc const& arg0 );
	~VRnVehicleSystemAirboat() override;

	struct VRnPontoonState
	{
		Vector tracePosition;
		float stiffness, damping, compressionDamping;
	};
	struct DebugRay
	{
		Vector start, end;
		float fraction;
	};

	struct Impact_t
	{
		Vector start = vec3_origin, direction = vec3_origin;
		float length = 0, distance = 0;
		bool hit = false, water = false, submerged = false;
		Vector point = vec3_origin, normal = vec3_origin;
		float depth = 0, friction = 0;
		int material = 0;
		float normalScale = 0;
		Vector pointVelocity = vec3_origin;
	};
	enum UprightAxis_t { Pitch, Roll };
	CPhysicsObject* GetWheel( int index ) const override;
	void UpdateThrottle( float throttle ) override;
	void Shutdown() override;
	void DrawDebug() const override;
	Vector GetLocalAngularVelocity() const;
	void PushAt( const Vector& impulse, const Vector& point );
	void PushCenter( const Vector& impulse );
	void RotPush( const Vector& impulse );
	void UpdateAirborneState( const Impact_t* impacts );
	void DoSimulationPontoonsGround( const VRnPontoonState& spring, const Impact_t& p, float dt );
	void DoSimulationPontoons( const Impact_t* impacts, float dt );
	void DoSimulationPontoonsWater( const Impact_t& p, float dt );
	void DoSimulationSteering( float dt );
	Vector LocalToWorldDirection( const Vector& direction ) const;
	Vector GetForwardWS() const;
	bool PostRaycasts( Impact_t* impacts );
	void ApplyLocalDrag( const Vector& drag, float scale );
	void DoSimulationTurbine( float dt );
	Vector WorldToLocalDirection( const Vector& direction ) const;
	void DoSimulationKeepUpright( UprightAxis_t axis, float stiffness, float damping, float limit, float threshold, float& previous, float dt );
	bool GetWheelContactPoint( int index, Vector* point, int* material ) const override;
	void GetDebugData( vehicle_debugcarsystem_t& data ) const override;
	float GetBodySpeed() const override;
	void DoSteering( float angle, bool analog ) override;
	void SetWheelTorque( int index, float torque ) override;
	bool UpdateGravityScale();
	float ComputeFrontPontoonWaveNoise( int index, float ratio ) const;
	void PreRaycasts( Impact_t* impacts, Ray_t* casts );
	float GetWaterDepth( const Vector& start ) const;
	void DoRaycasts( Impact_t* impacts );
	void PerformFrictionNotification( float loss, float dt, int material, IPhysicsCollisionData* data );
	void DoSimulationDrag( const Impact_t* impacts, float dt );
	void OnPreSimulate( float dt ) override;
	bool IsValid() const override;
	void OnPostSimulate( float dt ) override;
	int GetWheelCount() const override;
	bool IsWheelInContact( int index ) const override;
	float GetWheelAngularVelocity( int index ) const override;
	void SetHandbrake( bool enabled ) override;
	void SetPowerslide( float left, float right ) override;
	void ActivateBooster( float force, float duration, float delay ) override;
	void UpdateBooster( float dt ) override;
	float GetBoosterDelay() const override;
	float GetBoosterTimeToGo() const override;
	void SetSpringLength( int index, float length ) override;
	void SetWheelFriction( int index, float friction ) override;
	void OnWheelMaterialChanged( int index ) override;
	void SetWheelBrakeTorque( int index, float torque ) override;

	CPhysicsEnvironment* environment;
	CPhysicsObject* body;
	IPhysicsGameTrace* trace;
	int count;
	CPhysicsObject* wheels[VEHICLE_MAX_WHEEL_COUNT]{};
	VRnPontoonState pontoons[4]{};
	float mass = 0;
	Vector velocity = vec3_origin, localVelocity = vec3_origin;
	float speed = 0, gravity = 0;
	float steering = 0;
	bool reverseSteering = false, analogSteering = false;
	float previousSteering = 0, steeringTime = 0;
	float acceleration = 0;
	bool airborne = false, weakJump = false;
	float pitchError = 0, rollError = 0;
	DebugRay rays[4]{};
};

class CAirboatFrictionData final : public IPhysicsCollisionData
{
public:
	void GetSurfaceNormal( Vector& out ) override;
	void GetContactPoint( Vector& out ) override;
	void GetContactSpeed( Vector& out ) override;

	Vector point = vec3_origin, normal = vec3_origin, velocity = vec3_origin;
};
