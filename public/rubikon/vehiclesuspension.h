//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#pragma once
#include "graphedge.h"
#include "array.h"

class RnVehicleBodies;
class RnVehicleDesc;

class RnVehicleSuspension
{
public:
	RnVehicleSuspension( RnVehicleDesc const& desc, RnVehicleBodies const& bodies );
	~RnVehicleSuspension();

	struct Wheel
	{
		class RnWheelJoint* joint;
		float midpoint, maxTravel, forward, restLoad;
	};

	float GetWheelTravelFromMidpoint( int i, RnVehicleBodies const& bodies ) const;
	float GetWheelMaxTravel( int i ) const;
	float GetWheelCastDistAsFractionOfRadius() const;
	void SetWheelSpringPreloadForce( int i, float preload );
	void ConfigureRestLoads( RnVehicleDesc const& desc, RnVehicleBodies const& bodies );

	RnArray<Wheel> wheels;
	float castFraction = 0;
};
