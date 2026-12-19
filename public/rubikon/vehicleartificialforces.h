//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#pragma once

class RnVehicleBodies;
class RnVehicleDesc;
class RnVehicleDrivetrain;
class RnVehicleSteering;

class RnVehicleArtificialForces
{
public:
	RnVehicleArtificialForces( RnVehicleDesc const& desc );
	~RnVehicleArtificialForces();

	float GetHighCenteredThrustImpulse() const;
	float GetStraighteningYawDamping() const;
	void SetArtificialDrag( float value );
	void ApplyHighCenteredThrust( RnVehicleBodies const& bodies, RnVehicleDrivetrain const& drivetrain );
	void ApplyStraighteningYawDamping( float dt, RnVehicleBodies const& bodies, RnVehicleSteering const& steering );

	void ApplyArtificialDrag( float dt, RnVehicleBodies const& bodies );
	void OnPreSolve( float dt, RnVehicleBodies const& bodies, RnVehicleDrivetrain const& drivetrain, RnVehicleSteering const& steering );

	float thrustScale = 0, yawDamping = 0, yawSteeringThreshold = 0;
	float artificialDrag = 0, highCenteredThrustImpulse = 0, straighteningYawDamping = 0;
};
