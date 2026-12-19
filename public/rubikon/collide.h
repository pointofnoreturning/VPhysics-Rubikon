//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#pragma once

#include "gjkfeatures.h"
#include "param_types.h"
#include "sat.h"

struct RnSATCache
{
	enum Kind { Empty, FaceA, FaceB, Edges } kind;
	int first, second; // Reference face and support vertex, or edges A and B.
	float separation;
};

float rnDeepestPointSeparation( RnTransform const& a, RnTransform const& b, RnManifold const& m );
bool rnBuildEdgeContact( RnManifold& m, RnTransform const& a, RnHull const* ha, RnTransform const& b, RnHull const* hb, RnEdgeQuery const& q, RnSATCache& cache, int triangle );
RnVector3 rnPolygonCenter( RnArray<RnClipVertex> const& polygon );
void rnBuildFaceContact( RnManifold& m, RnTransform const& a, RnHull const* ha, int face, RnTransform const& b, RnHull const* hb, bool flip, int triangle );
bool rnBuildFaceContact( RnManifold& m, RnTransform const& a, RnCapsule const& capsule, RnTransform const& b, RnHull const* hb, RnFaceQuery const& q, int triangle );
bool rnBuildFaceContact( RnManifold& m, RnTransform const& a, RnHull const* ha, RnTransform const& b, RnHull const* hb, RnFaceQuery const& q, bool flip, RnSATCache& cache, int triangle );
void rnCollide( RnManifold& m, RnTransform const& a, RnCapsule const& capsule, RnTransform const& b, RnHull const* hb, int triangle );
void rnCollide( RnManifold& m, RnTransform const& a, RnHull const* ha, RnTransform const& b, RnHull const* hb, RnSATCache& cache, int triangle );
void rnCollide( RnManifold& m, RnTransform const& a, RnHull const* ha, RnGJKWitness wa, RnTransform const& b, RnHull const* hb, RnGJKWitness wb, RnGJKQuery const& q, int triangle );
