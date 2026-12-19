//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#pragma once
#include "tier1/strtools.h"
#include "datamap.h"
#include "vphysics_interface.h"

class vphysics_save_cphysicsobject_t
{
public:
	DECLARE_SIMPLE_DATADESC();
	const CPhysCollide* collide;
	const char* name;
	float sphereRadius;
	bool isStatic, collisionEnabled, gravityEnabled, dragEnabled, motionEnabled, isAsleep, isTrigger, asleepSinceCreation, hasTouchedDynamic, hasShadowController;
	unsigned short collideType, gameIndex;
	int hingeAxis, materialIndex;
	float mass;
	Vector rotInertia;
	float speedDamping, rotSpeedDamping;
	Vector massCenterOverride;
	int callbacks, gameFlags;
	unsigned contentsMask;
	float volume, dragCoefficient, angDragCoefficient;
	IPhysicsShadowController* shadow;
	Vector origin;
	QAngle angles;
	Vector velocity, angVelocity;
};

class CPhysicsObject;
objectparams_t TemplateToParams( vphysics_save_cphysicsobject_t& saved, const char* name, void* gameData );
CPhysicsObject* CreateObjectFromTemplate( IPhysicsEnvironment* env, const vphysics_save_cphysicsobject_t& saved, objectparams_t& params );
