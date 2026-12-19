//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#pragma once

#include "vphysics_interface.h"
#include "vphysics/collision_set.h"

class CPhysicsCollisionSet final : public IPhysicsCollisionSet
{
public:
	static constexpr int MaxElements = 32;

	void	EnableCollisions( int index0, int index1 ) override;
	void	DisableCollisions( int index0, int index1 ) override;

	bool	ShouldCollide( int index0, int index1 ) override;

private:
	static bool Valid( int a, int b )
	{
		return static_cast<unsigned>( a | b ) < MaxElements;
	}

	unsigned int m_rows[MaxElements] = {};
};
