//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#pragma once

class IVRnPhysicsController
{
public:
	virtual ~IVRnPhysicsController() = default;
	virtual int GetPriority() const = 0;
	virtual bool WantsGravityFirst() const
	{
		return GetPriority() <= 999;
	}
	virtual void OnPreSimulate( float ) = 0;
	virtual void OnPostSimulate( float )
	{
	}
};
