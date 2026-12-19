//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#pragma once
#include "tier1/strtools.h"
#include "datamap.h"

#include "vphysics/constraints.h"
#include <vector>

class CPhysicsConstraint;
class vphysics_save_cphysicsconstraintgroup_t : public constraint_groupparams_t
{
public:
	bool isActive;
	DECLARE_SIMPLE_DATADESC();
};

class CPhysicsConstraintGroup final : public IPhysicsConstraintGroup
{
public:
	CPhysicsConstraintGroup();
	~CPhysicsConstraintGroup();

	void	Activate() override;
	bool	IsInErrorState() override;
	void	ClearErrorState() override;
	void	GetErrorParams( constraint_groupparams_t* pParams ) override;
	void	SetErrorParams( const constraint_groupparams_t& params ) override;
	void	SolvePenetration( IPhysicsObject* pObj0, IPhysicsObject* pObj1 ) override;
	void AddConstraint( CPhysicsConstraint* constraint );
	void WriteToTemplate( vphysics_save_cphysicsconstraintgroup_t& header ) const;
	void RemoveConstraint( CPhysicsConstraint* constraint );

private:
	std::vector<CPhysicsConstraint*> constraints;
	constraint_groupparams_t params{};
	bool active = false;
};
