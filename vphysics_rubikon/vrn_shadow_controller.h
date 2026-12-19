//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#pragma once
#include "tier1/strtools.h"
#include "datamap.h"

#include "vrn_object.h"
#include "vrn_controller.h"

class vphysics_save_cshadowcontroller_t;
struct VRnShadowState
{
	RnTransform target{{},{0,0,0,1}};
	RnVector3 lastPosition{}, impulse{};
	float maxAngular = 0, maxDampAngular = 0, maxSpeed = 0, maxDampSpeed = 0;
	float dampFactor = 1, teleportDistance = 0;
};

class CPhysicsShadowController final : public IPhysicsShadowController, public IVRnPhysicsController
{
public:
	explicit CPhysicsShadowController( const vphysics_save_cshadowcontroller_t& );
	CPhysicsShadowController( CPhysicsObject*, bool, bool );
	~CPhysicsShadowController() override;

	void	Update( const Vector& position, const QAngle& angles, float timeOffset ) override;
	void	MaxSpeed( float maxSpeed, float maxAngularSpeed ) override;
	void	StepUp( float height ) override;

	void	SetTeleportDistance( float teleportDistance ) override;
	bool	AllowsTranslation() override;
	bool	AllowsRotation() override;

	void	SetPhysicallyControlled( bool isPhysicallyControlled ) override;
	bool	IsPhysicallyControlled() override;
	void	GetLastImpulse( Vector* pOut ) override;
	void	UseShadowMaterial( bool bUseShadowMaterial ) override;
	void	ObjectMaterialChanged( int materialIndex ) override;

	float	GetTargetPosition( Vector* pPositionOut, QAngle* pAnglesOut ) override;

	float	GetTeleportDistance() override;
	void	GetMaxSpeed( float* pMaxSpeedOut, float* pMaxAngularSpeedOut ) override;

	void WriteToTemplate( vphysics_save_cshadowcontroller_t& );
	void InitFromTemplate( const vphysics_save_cshadowcontroller_t& );
	void OnPreSimulate( float ) override;
	int GetPriority() const override;
	void AttachObject();
	void DetachObject();

	CVRnTrackedObject tracked;
	VRnShadowState state;
	float remaining = 0, damping = 0;
	RnVector3 inertia{};
	float mass = 0;
	unsigned short callbacks = 0, material = 0;
	bool enabled = false, translation = false, rotation = false, physical = false;
};

struct vphysics_save_vector_t
{
	float value[3];
};

class vphysics_save_cshadowcontroller_t
{
public:
	DECLARE_SIMPLE_DATADESC();
	CPhysicsObject* object;
	float secondsToArrival;
	vphysics_save_vector_t saveRot, savedRI, currentSpeed;
	float savedMass;
	int savedMaterial, savedFlags;
	bool enable, allowPhysicsMovement, allowPhysicsRotation, isPhysicallyControlled;
	hlshadowcontrol_params_t shadowParams;
};

void ConvertShadowControllerToRubikon( const hlshadowcontrol_params_t&, VRnShadowState& );
void VRnConvertShadowControllerToHL( const VRnShadowState&, hlshadowcontrol_params_t& );
float ComputeShadowController( CPhysicsObject*, VRnShadowState&, float, float );
