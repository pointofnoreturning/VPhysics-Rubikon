//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#pragma once

#include <vector>
#include "rubikon/graphedge.h"
#include "vphysics_interface.h"
#include "vphysics/friction.h"

class CPhysicsFrictionSnapshot final : public IPhysicsFrictionSnapshot
{
public:
	explicit CPhysicsFrictionSnapshot( RnBody* );
	~CPhysicsFrictionSnapshot() override;

	bool			IsValid() override;

	IPhysicsObject*	GetObject( int index ) override;
	int				GetMaterial( int index ) override;

	void			GetContactPoint( Vector& out ) override;

	void			GetSurfaceNormal( Vector& out ) override;
	float			GetNormalForce() override;
	float			GetEnergyAbsorbed() override;

	void			RecomputeFriction() override;
	void			ClearFrictionForce() override;

	void			MarkContactForDelete() override;
	void			DeleteAllMarkedContacts( bool wakeObjects ) override;

	void			NextFrictionData() override;
	float			GetFrictionCoefficient() override;

	bool IsTouching() const;

private:
	IPhysicsObject* GetObject() const;
	IPhysicsObject* GetOtherObject() const;
	bool FindNextManifold( RnContact* contact );
	bool FindFirstManifold();
	void FindFirstContact();
	void FindNextContact();

	RnBody* body;
	RnContactEdge* edge;
	std::vector<RnContact*> marked;
	int manifold = 0, point = 0;
};
