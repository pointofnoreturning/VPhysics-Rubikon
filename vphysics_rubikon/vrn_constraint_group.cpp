//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#include "vrn_constraint_group.h"
#include "vrn_util.h"

#include "vrn_constraint.h"

void CPhysicsConstraintGroup::Activate()
{
	active = true;

	for ( CPhysicsConstraint* c : constraints )
		c->Activate();
}

bool CPhysicsConstraintGroup::IsInErrorState()
{
	return false;
}

void CPhysicsConstraintGroup::ClearErrorState()
{
}

void CPhysicsConstraintGroup::GetErrorParams( constraint_groupparams_t* pParams )
{
	if ( pParams )
		*pParams = params;
}

void CPhysicsConstraintGroup::SetErrorParams( const constraint_groupparams_t& params )
{
	this->params = params;
}

void CPhysicsConstraintGroup::SolvePenetration( IPhysicsObject* pObj0, IPhysicsObject* pObj1 )
{
}

CPhysicsConstraintGroup::~CPhysicsConstraintGroup()
{
	for ( CPhysicsConstraint* c : constraints )
		c->OnGroupDeleted(this);
}

CPhysicsConstraintGroup::CPhysicsConstraintGroup()
{
}

void CPhysicsConstraintGroup::AddConstraint( CPhysicsConstraint* constraint )
{
	constraints.push_back(constraint);
}

void CPhysicsConstraintGroup::WriteToTemplate( vphysics_save_cphysicsconstraintgroup_t& header ) const
{
	static_cast<constraint_groupparams_t&>(header) = params;
	header.isActive = active;
}

void CPhysicsConstraintGroup::RemoveConstraint( CPhysicsConstraint* constraint )
{
	Erase( constraints, constraint );
}
