//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#pragma once

#include "vrn_object.h"
#include "vrn_controller.h"
#include "vphysics/player_controller.h"

class VRnPlayerControllerListenerAttachment final : public IVRnListenerAttachment
{
public:
	void OnVRnObjectAttached( CPhysicsObject* object ) override;
	void OnVRnObjectDetached( CPhysicsObject* object, bool destroyed ) override;
	float savedAngularDamping = 0;
};

class CPhysicsPlayerController final : public IPhysicsPlayerController, public IVRnPhysicsController
{
public:
	explicit CPhysicsPlayerController( CPhysicsObject* object );
	~CPhysicsPlayerController() override;

	void			Update( const Vector& position, const Vector& velocity, float secondsToArrival, bool onground, IPhysicsObject* ground ) override;
	void			SetEventHandler( IPhysicsPlayerControllerEvent* handler ) override;
	bool			IsInContact() override;
	void			MaxSpeed( const Vector& maxVelocity ) override;

	void			SetObject( IPhysicsObject* pObject ) override;
	int				GetShadowPosition( Vector* position, QAngle* angles ) override;
	void			StepUp( float height ) override;
	void			Jump() override;
	void			GetShadowVelocity( Vector* velocity ) override;
	IPhysicsObject*	GetObject() override;
	void			GetLastImpulse( Vector* pOut ) override;

	void			SetPushMassLimit( float maxPushMass ) override;
	void			SetPushSpeedLimit( float maxPushSpeed ) override;

	float			GetPushMassLimit() override;
	float			GetPushSpeedLimit() override;
	bool			WasFrozen() override;
	int GetContactState( unsigned short flags );
	int GetPriority() const override;
	void OnPreSimulate( float dt ) override;
	void OnPostSimulate( float dt ) override;

private:
	bool TryTeleportObject();
	bool ClampPushVelocity( RnVector3& velocity );
	bool DepenetratePlayerObject();
	RnVector3 GroundVelocity() const;

	VRnPlayerControllerListenerAttachment attachment;
	CVRnTrackedObject player, ground;
	IPhysicsPlayerControllerEvent* handler = nullptr;
	float teleportDistance = 24, damping = 1, remaining = 0;
	float pushMass = 50000, pushSpeed = 10000;
	RnVector3 target{}, localTarget{}, maxSpeed{}, targetVelocity{}, lastImpulse{};
	bool active = false, updated = false;
};
