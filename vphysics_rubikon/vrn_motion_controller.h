//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#pragma once

#include "vrn_object.h"
#include "vrn_controller.h"
#include "datamap.h"

class vphysics_save_motioncontroller_t
{
public:
	DECLARE_SIMPLE_DATADESC();
	CUtlVector<IPhysicsObject*> m_objectList;
	int m_nPriority = 0;
};

class CPhysicsMotionController final : public IPhysicsMotionController, public IVRnPhysicsController
{
public:
	CPhysicsMotionController( IMotionEvent* arg0 );
	~CPhysicsMotionController();

	void	SetEventHandler( IMotionEvent* handler ) override;
	void	AttachObject( IPhysicsObject* pObject, bool checkIfAlreadyAttached ) override;
	void	DetachObject( IPhysicsObject* pObject ) override;

	int		CountObjects() override;
	void	GetObjects( IPhysicsObject** pObjectList ) override;
	void	ClearObjects() override;
	void	WakeObjects() override;

	void	SetPriority( priority_t priority ) override;
	void InitFromTemplate( vphysics_save_motioncontroller_t const& arg0 );
	void WriteToTemplate( vphysics_save_motioncontroller_t& arg0 );
	void OnPreSimulate( float dt ) override;
	int GetPriority() const override;

	IMotionEvent* handler;
	int priority = 500;
	CVRnTrackedObjectList tracked;
};
