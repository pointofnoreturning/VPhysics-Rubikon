//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#pragma once
#include "array.h"
#include "graphedge.h"

struct RnManifold;
struct RnVector3;
class RnVehicleBodies;
class RnVehicleDesc;
struct RnVehicleSurfaceMaterial
{
	float friction, scale, drag;
	unsigned char reserved00c[12]; // Material overrides copy all 24 bytes.
};
class RnWheelContact;
struct RnWheelContactConstraint;
class RnWheelManifoldExtraData;

class RnVehicleTireModelParams
{
public:
	float CalcEffectiveFrictionCoeff( float slip ) const;
	bool IsValid() const;
	void GetFrictionCurve( int count, float* samples ) const;

	float peak, sliding, peakSlip, slidingSlip, slope;
};

class RnVehicleTire
{
public:
	void UpdateNormalizingFactors();
	void CalcCombinedSlipFriction( float side, float speed, float spin, float& x, float& y, float& normalized ) const;

	float radius;
	RnVehicleTireModelParams lateral, longitudinal;
	float frictionScale, blend;
	float accumulatedSlip[3];
	float rollingSum[2], surfaceFriction, staticSum[2], normalImpulse, pitch;
	RnVector3 velocity, angularVelocity;
	unsigned fluidType;
	float submerged, fluidFriction, fluidDrag;
	unsigned pendingType;
	float pendingSubmerged, pendingFriction, pendingDrag;
	unsigned char padding094[4];
	RnVehicleSurfaceMaterial material;
	bool overrideMaterial;
	float lateralScale, longitudinalScale;
	unsigned char padding0bc[4];
};

class RnVehicleTires
{
public:
	RnVehicleTires( RnVehicleDesc const& desc, RnVehicleBodies const& bodies );
	~RnVehicleTires();

	bool IsWheelInContact( int i ) const;
	float GetWheelRadius( int i ) const;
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
	void GetWheelAverageContactProperties( int i, RnVehicleBodies const& bodies, RnVector3& point, RnVector3& normal, RnVector3& velocity ) const;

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

	void ModifyContactNormal( const RnVehicleBodies& bodies, int i, const RnVector3& point, RnVector3& n ) const;
	void ModifyContactLeverArm( const RnVehicleBodies& bodies, int i, const RnVector3& normal, RnVector3& arm ) const;

	static void WarmstartTireFrictionConstraint( const RnWheelContactConstraint& c, RnVector3* velocities );
	void GetContactProperties( const RnVehicleTire& tire, bool first, const RnWheelContact* contact, const RnManifold& m, float* friction, float* drag ) const;

	void LoadTireFrictionConstraint( const RnVehicleBodies& bodies, const RnWheelContact* contact, const RnManifold& m, const RnWheelManifoldExtraData& e, const RnVector3* velocities, RnWheelContactConstraint& c );

	static void SolveTireDrag( RnWheelContactConstraint& c, RnVector3* velocities );
	static void SolveTireFrictionConstraint( RnWheelContactConstraint& c, RnVector3* velocities );
	void SaveTireFrictionConstraint( const RnVehicleBodies& bodies, const RnWheelContactConstraint& c, RnManifold& m, RnWheelManifoldExtraData& e );

	void OnPreSolve( RnVehicleBodies const& bodies );
	void OnPostSolve( float dt );

	RnArray<RnVehicleTire> tires;
	float blendStart = 0, blendEnd = 0, minPitch = 0, sideFriction = 1;
	float forwardScale = 1, lateralScale = 1, sideForwardScale = 1, sideLateralScale = 1;
	bool solving = false;
};
