//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#pragma once
#include "rubikon/convexcontact.h"
#include "rubikon/world.h"
#include "rubikon/array.h"

class RnBVH;

class RnMeshContact : public RnContact
{
public:
	RnMeshContact( RnWorld* world, RnShape* convex, RnShape* mesh );
	~RnMeshContact() override;

	struct RnCluster
	{
		RnVector3 normal;
		RnArray<int> indices;
	};

	static void MatchManifolds( RnArray<RnManifold>& current, RnArray<RnManifold> const& previous, RnArray<int>* matches );

	void RefreshCache();
	float ComputeTOI( RnSweep const& a, RnSweep const& b, float maxTime ) override;
	void BuildTriangleManifolds( RnArray<RnManifold>& out );
	static void CullInternalContactManifolds( RnTransform const& a, RnTransform const& b, RnBVH const* mesh, RnArray<RnManifold>& contacts );

	void BuildTriangleClusters( RnArray<RnCluster>& clusters, RnArray<RnManifold> const& contacts );
	void BuildClusterManifolds( RnArray<RnCluster> const& clusters, RnArray<RnManifold> const& contacts );
	void Collide() override;

	RnBounds3 cachedBounds;           // world space
	RnArray<int> triangles;
	RnArray<RnContactCache> caches;
};
