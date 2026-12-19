//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#pragma once
#include "contact.h"
#include "collide.h"

struct RnContactCache
{
	RnSATCache sat;
	RnGJKSimplexCache simplex;
};

class RnConvexContact : public RnContact
{
public:
	RnConvexContact( RnWorld* world, RnShape* a, RnShape* b );
	~RnConvexContact() override;

	void Collide() override;
	float ComputeTOI( RnSweep const& a, RnSweep const& b, float maxTime ) override;

	RnContactCache cache{};
};

using RnCollisionFunction = void( RnManifold&, RnTransform const&, RnShape const*,
                                  RnTransform const&, RnShape const*, RnContactCache& );
RnCollisionFunction rnCollideHulls, rnCollideCapsuleHull, rnCollideCapsules;
RnCollisionFunction rnCollideSphereCapsule, rnCollideSpheres, rnCollideSphereHull;

namespace RnContactGeometry
{
void CapsuleHull( RnManifold&, RnTransform const&, RnCapsule const&, RnTransform const&,
                  RnHull const*, RnContactCache&, int triangle );
void Rounded( RnManifold&, RnTransform const&, RnVector3, float, RnTransform const&,
              RnVector3, float, RnContactCache&, int triangle, float margin );
}
