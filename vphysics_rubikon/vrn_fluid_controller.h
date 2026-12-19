//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#pragma once

#include "vrn_controller.h"
#include "vrn_object.h"
#include "mathlib/mathlib.h"

struct RnWaterDisplacement;
class RnShape;

class CPhysicsFluidController final : public IPhysicsFluidController, public IVRnPhysicsController
{
public:
	CPhysicsFluidController( RnWorld*, CPhysicsObject*, const fluidparams_t* );
	~CPhysicsFluidController() override;

	void SetGameData( void* ) override;
	void* GetGameData() const override;
	void GetSurfacePlane( Vector*, float* ) const override;
	float GetDensity() const override;
	void WakeAllSleepingObjects() override;
	int GetContents() const override;
	int GetPriority() const override;
	void OnPreSimulate( float ) override;

private:
	cplane_t GetSurfacePlane() const;
	void ClearShapesInFluid();
	void CollectShapesInFluid();
	static float ComputeOrthographicArea( CPhysicsObject*, const RnVector3& );
	static RnBounds3 ComputeLocalBounds( CPhysicsObject* );
	float GetEffectiveFluidDensityForObject( CPhysicsObject* );
	RnVector3 CalculateBuoyancyForce( CPhysicsObject*, const RnWaterDisplacement& );
	void CalculateDrag( CPhysicsObject*, float density, float submerged, float volume,
	                    const RnVector3& center, RnVector3& force, RnVector3& torque );
	void ApplyForcesToBody( RnBody*, RnShape* const*, size_t );
	void ApplyForcesToShapesInFluid();

	RnWorld* world;
	CVRnTrackedObject fluid;
	std::vector<RnShape*> shapes;
	CVRnTrackedObjectList tracked;
	fluidparams_t params;
	cplane_t localPlane{};
};
