//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#pragma once
#include "vehiclebodies.h"
#include "vehicletires.h"

#include "joint.h"
#include "vehicleaero.h"
#include "vehicleartificialforces.h"
#include "vehicledrivetrain.h"
#include "vehiclesteering.h"
#include "vehiclesuspension.h"
#include "vehiclestabilizer.h"

class RnVehicleDesc
{
public:
	struct Wheel
	{
		RnBody* body = nullptr;
		RnWheelJoint* joint = nullptr;
		RnVehicleTireModelParams lateral{}, longitudinal{};
		float linearDamping = 0, angularDamping = 0;
	};
	struct Axle
	{
		RnArray<int> indices;
		float forwardTorque = 0, reverseTorque = 0, brakeTorque = 0, maxHandbrakeTorque = 0;
		bool steered = false;
	};

	bool IsValid() const;

	RnBody* chassis = nullptr;
	int axes = 0;
	RnArray<Wheel> wheels;
	RnArray<Axle> axles;
	float lowSpeedTorqueScale = 0, fullTorqueSpin = 0, topSpeedKmh = 0, reverseSpeedKmh = 0, driveBlend = 0;
	float linearDamping = 0, angularDamping = 0;
	RnVector3 linearDrag{}, angularDrag{}, frontDownforce{}, rearDownforce{};
	float dragPosition = 0, downforcePosition = 0, preloadFraction = 0, castFraction = 0;
	float thrustScale = 0, yawDamping = 0, yawSteeringThreshold = 0;
	float contactAngle = RnGeometryMath::HalfPi, sideFriction = 1;
	float forwardScale = 1, lateralScale = 1, sideForwardScale = 1, sideLateralScale = 1;
	float maxSteeringAngle = 0, steeringFriction = 0;
	bool stabilizeRoll = false, stabilizePitch = false;
	float gravityScale = 1, totalMass = 0, blendStart = 0, blendEnd = 0;
};

class RnVehicle : public RnJoint
{
public:
	// Requires a valid descriptor. Bodies and wheel joints must outlive the vehicle.
	RnVehicle( RnWorld* owner, RnVehicleDesc const& desc );
	~RnVehicle() override;
	RnVehicle( const RnVehicle& ) = delete;
	RnVehicle& operator=( const RnVehicle& ) = delete;

	int LoadVelocityConstraints( unsigned char* buffer, RnVector3* velocities, int chassisIndex, int firstWheelIndex, float dt ) override;

	int SolveVelocityConstraints( unsigned char* buffer, RnVector3* velocities ) override;
	int SaveVelocityConstraints( unsigned char* buffer ) override;
	bool ProjectPositionConstraints() override;
	float GetConstraintTorque( float dt ) const override;
	float GetConstraintForce( float dt ) const override;
	RnVehicleBodies& GetBodies();
	const RnVehicleBodies& GetBodies() const;
	RnVehicleTires& GetTires();
	const RnVehicleTires& GetTires() const;
	RnBody* GetChassisBody() const;
	float GetChassisWeight() const;
	RnVector3 GetLocalChassisForward() const;
	RnVector3 GetChassisForward() const;
	RnVector3 GetChassisLeft() const;
	RnVector3 GetChassisUp() const;
	float GetChassisPitch() const;
	float GetChassisYaw() const;
	float GetChassisRoll() const;
	float GetForwardSpeed() const;
	float GetForwardSpeedRelativeToGround() const;
	float GetVerticalSpeed() const;
	RnVector3 GetAngularVelocity() const;
	float GetDrivetrainLimitedTopSpeed() const;
	float GetDrivetrainLimitedTopSpeedReverse() const;
	int GetAxleCount() const;
	void SetAxleMaxHandbrakeTorque( int axle, float torque );
	int GetWheelCount() const;
	RnBody* GetWheelBody( int i ) const;
	float GetWheelSpinAngle( int i ) const;
	float GetWheelSpinAngularVelocity( int i ) const;
	bool IsWheelSteered( int i ) const;
	float GetWheelSteeringAngle( int i ) const;
	RnVector3 GetWheelCenter( int i ) const;
	RnQuaternion GetWheelPlaneOrientation( int i ) const;
	RnVector3 GetWheelForward( int i ) const;
	RnVector3 GetWheelLeft( int i ) const;
	RnVector3 GetWheelUp( int i ) const;
	float GetWheelSuspensionTravelFromMidpoint( int i ) const;
	float GetWheelMaxTravel( int i ) const;
	RnVector3 GetWheelPosAtMinTravel( int i ) const;
	float GetWheelCastDistAsFractionOfRadius() const;
	void SetWheelSpringPreloadForce( int i, float preload );
	float GetWheelRadius( int i ) const;
	float GetWheelHalfThickness( int i ) const;
	const RnVector3* GetWheelGJKHullVertices( int i ) const;
	int GetWheelGJKHullVertexCount( int i ) const;
	bool IsWheelInContact( int i ) const;
	float GetWheelRollingFrictionBlend( int i ) const;
	float GetWheelLateralSlip( int i ) const;
	float GetWheelLongitudinalSlip( int i ) const;
	float GetWheelNormalizedCombinedSlip( int i ) const;
	float GetWheelLateralPeakSlip( int i ) const;
	float GetWheelLateralFullSlidingSlip( int i ) const;
	float GetWheelLongitudinalPeakSlip( int i ) const;
	float GetWheelLongitudinalFullSlidingSlip( int i ) const;
	float GetWheelLateralEffectiveFrictionCoeff( int i ) const;
	float GetWheelLongitudinalEffectiveFrictionCoeff( int i ) const;
	float GetWheelCurMaxLateralFrictionForce( int i ) const;
	float GetWheelCurMaxLongitudinalFrictionForce( int i ) const;
	float GetWheelOtherSurfaceFrictionCoeff( int i ) const;
	void GetWheelLateralFrictionCurve( int i, int count, float* samples ) const;
	void GetWheelLongitudinalFrictionCurve( int i, int count, float* samples ) const;
	void GetWheelAverageContactProperties( int i, RnVector3& point, RnVector3& normal ) const;
	float GetSmallestWheelContactPlanePitch() const;
	void SetWheelFrictionScale( int i, float scale );
	void SetWheelContactMaterialOverride( int i, RnVehicleSurfaceMaterial const& material );
	void ClearWheelContactMaterialOverride( int i );
	const RnVehicleSurfaceMaterial* GetWheelContactMaterialOverride( int i ) const;
	unsigned int GetWheelInFluidType( int i ) const;
	float GetFractionOfWheelSubmerged( int i ) const;
	float GetWheelFluidFrictionScale( int i ) const;
	float GetWheelFluidDrag( int i ) const;
	void ModifyPendingWheelFluidState( int i, unsigned int type, float fraction, float frictionScale, float drag );

	RnVector3 GetLinearDragLever() const;
	RnVector3 GetFrontDownforceLever() const;
	RnVector3 GetRearDownforceLever() const;
	RnVector3 GetLinearDragForce() const;
	RnVector3 GetAngularDragTorque() const;
	RnVector3 GetFrontDownforce() const;
	RnVector3 GetRearDownforce() const;
	float GetThrottle() const;
	void SetThrottle( float value );
	float GetBrake() const;
	void SetBrake( float value );
	float GetHandbrake() const;
	void SetHandbrake( float value );
	float GetSteeringInput() const;
	void SetSteeringInput( float value );
	void SetSteeringAngle( float requestedAngle );
	float GetMaxSteeringAngle() const;
	void SetSteeringMotorEnabled( bool enabled );
	void SetDriveTorqueScale( float value );
	void SetDrivetrainLimitedTopSpeed( float value );
	void SetDrivetrainLimitedTopSpeedScale( float value );
	void SetTargetStabilizedPitch( float value );
	float GetTargetStabilizedPitch() const;
	void SetStabilizedPitchFrequency( float value );
	float GetStabilizedPitchFrequency() const;
	void SetTargetStabilizedRoll( float value );
	float GetTargetStabilizedRoll() const;
	void SetStabilizedRollFrequency( float value );
	float GetStabilizedRollFrequency() const;
	void SetStabilizerFadeOutStartAngle( float value );
	void SetStabilizerFadeOutEndAngle( float value );
	RnVehicleStabilizer* GetStabilizer();
	const RnVehicleStabilizer* GetStabilizer() const;
	float GetHighCenteredThrustImpulse() const;
	float GetStraighteningYawDamping() const;
	void SetArtificialDrag( float value );
	RnVehicleBodies::CastResult CastWheel( int i, RnVector3 const& startPosition, RnVector3 const& displacement ) const;

	void OnPreSolve( float dt );
	void ProcessWheelContacts();
	void OnPostSolve( float dt );

	RnVehicleBodies bodies;
	RnVehicleAero aero;
	RnVehicleArtificialForces artificial;
	RnVehicleDrivetrain drivetrain;
	RnVehicleSteering steering;
	RnVehicleSuspension suspension;
	RnVehicleTires tires;
	RnVehicleStabilizer stabilizer;
	bool hasStabilizer;
};

RnVehicle* rnFindVehicle( const RnBody* body, int* index );
