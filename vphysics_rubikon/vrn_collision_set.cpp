//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#include "vrn_collision_set.h"

void CPhysicsCollisionSet::EnableCollisions( int index0, int index1 )
{
	if ( !Valid( index0, index1 ) )
		return;

	m_rows[index0] |= ( 1u << index1 );
	m_rows[index1] |= ( 1u << index0 );
}

void CPhysicsCollisionSet::DisableCollisions( int index0, int index1 )
{
	if ( !Valid( index0, index1 ) )
		return;

	m_rows[index0] &= ~( 1u << index1 );
	m_rows[index1] &= ~( 1u << index0 );
}

bool CPhysicsCollisionSet::ShouldCollide( int index0, int index1 )
{
	return Valid( index0, index1 ) && ( m_rows[index0] & ( 1u << index1 ) ) != 0;
}
