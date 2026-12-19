//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#pragma once

#include "array.h"
#include "serialize.h"

struct RnCapsule
{
	RnVector3 endpoints[2];
	float radius;
};

class RnFaceQuery
{
public:
	bool IsValid() const;

	int face;
	int vertex; // Support vertex or capsule endpoint.
	float separation;
};

class RnEdgeQuery
{
public:
	bool IsValid() const;

	int edgeA, edgeB;
	float separation;
};

// The type selects the reference or incident shape for each edge index.
enum class RnFeatureType : std::uint8_t { Reference = 0, Incident = 1 };

struct RnFeaturePair
{
	RnFeatureType inType;
	std::uint8_t inIndex;
	RnFeatureType outType;
	std::uint8_t outIndex;
};

struct RnClipVertex
{
	RnVector3 position;
	float distance;
	RnFeaturePair feature;
};

float rnProject( RnPlane3 const& plane, RnHull const* hull );
void rnQueryFaceDirections( RnFaceQuery& out, RnTransform const& a, RnCapsule const& capsule, RnTransform const& b, RnHull const* hull );
void rnQueryFaceDirections( RnFaceQuery& out, RnTransform const& a, RnHull const* hullA, RnTransform const& b, RnHull const* hullB );
bool rnIsMinkowskiFace( RnVector3 const& a, RnVector3 const& b, RnVector3 const& direction );
bool rnIsMinkowskiFace( RnVector3 const& a, RnVector3 const& b, RnVector3 const& ab, RnVector3 const& c, RnVector3 const& d, RnVector3 const& cd );
float rnProject( RnVector3 const& pointA, RnVector3 const& edgeA, RnVector3 const& centerA, RnVector3 const& pointB, RnVector3 const& edgeB, RnVector3 const& );
void rnQueryEdgeDirections( RnEdgeQuery& out, RnTransform const& a, RnCapsule const& capsule, RnTransform const& b, RnHull const* hull );
void rnQueryEdgeDirections( RnEdgeQuery& out, RnTransform const& a, RnHull const* hullA, RnTransform const& b, RnHull const* hullB );

// Re-evaluate one cached axis in the same frame as the full SAT search.
RnFaceQuery rnTestFace( RnTransform const& a, RnHull const* hullA, RnTransform const& b, RnHull const* hullB, int face );
bool rnTestEdges( RnEdgeQuery& query, RnTransform const& a, RnHull const* hullA, RnTransform const& b, RnHull const* hullB );
