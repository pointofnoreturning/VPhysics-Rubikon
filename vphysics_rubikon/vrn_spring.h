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

class RnDistanceJoint;

class vphysics_save_cphysicsspring_t : public springparams_t
{
public:
	DECLARE_SIMPLE_DATADESC();

	CPhysicsObject* pObjStart = nullptr;
	CPhysicsObject* pObjEnd = nullptr;
};

class CPhysicsSpring final : public IPhysicsSpring, public IVRnListenerAttachment
{
public:
	CPhysicsSpring( RnWorld* owner, CPhysicsObject* first, CPhysicsObject* second, springparams_t* params );
	~CPhysicsSpring() override;

	void GetEndpoints( Vector* worldPositionStart, Vector* worldPositionEnd ) override;
	void SetSpringConstant( float value ) override;
	void SetSpringDamping( float value ) override;
	void SetSpringLength( float value ) override;
	IPhysicsObject* GetStartObject() override;
	IPhysicsObject* GetEndObject() override;

	void OnVRnObjectDetached( CPhysicsObject*, bool destroyed ) override;
	void SetParameters( float stiffness, float damping );
	void WriteToTemplate( vphysics_save_cphysicsspring_t& saved );

	RnWorld* world;
	CVRnTrackedObject start, end;
	RnDistanceJoint* joint = nullptr;
	bool onlyStretch;
	RnVector3 localStart, localEnd;
	float naturalLength, constant, damping, relativeDamping;
};
