//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#pragma once
#include "graphedge.h"

class RnVehicleBodies;
class RnVehicleDesc;

class RnVehicleAero
{
public:
	RnVehicleAero( RnVehicleDesc const& desc, RnVehicleBodies const& bodies );
	~RnVehicleAero();

	void UpdateDrag( float dt, RnVehicleBodies const& bodies );
	void UpdateDownforce( RnVehicleBodies const& bodies );
	void OnPreSolve( float dt, RnVehicleBodies const& bodies );
	RnVector3 GetLinearDragLever() const;
	RnVector3 GetFrontDownforceLever() const;
	RnVector3 GetRearDownforceLever() const;
	RnVector3 GetLinearDragForce() const;
	RnVector3 GetAngularDragTorque() const;
	RnVector3 GetFrontDownforce() const;
	RnVector3 GetRearDownforce() const;

	RnVector3 linearDrag{}, angularDrag{}, frontCoefficients{}, rearCoefficients{};
	float dragOffset = 0, frontOffset = 0, rearOffset = 0;
	RnVector3 linearDragLever{}, frontDownforceLever{}, rearDownforceLever{};
	RnVector3 linearDragForce{}, angularDragTorque{}, frontDownforce{}, rearDownforce{};
};
