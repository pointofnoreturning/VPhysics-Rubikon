//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#pragma once

#include "vrn_controller.h"

class RnWorld;

class VRnPhysicsDragController final : public IVRnPhysicsController
{
public:
	explicit VRnPhysicsDragController( RnWorld* owner )
		: world(owner)
	{
	}

	float GetAirDensity() const
	{
		return density;
	}

	void SetAirDensity( float value )
	{
		density = value;
	}

	int GetPriority() const override
	{
		return 500;
	}
	void OnPreSimulate( float dt ) override;

	RnWorld* world;
	float density = 2;
};
