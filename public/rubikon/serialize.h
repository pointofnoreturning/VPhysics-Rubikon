//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#pragma once

#include "rnmath.h"
#include "serializehelpers.h"
#include <cstddef>
#include <cstdint>

struct RnPlane3
{
	RnVector3 normal;
	float distance;
};

template <class T> using RnHullOffset = RnRelativeOffset<T>;

class RnHull
{
public:
	struct HalfEdge
	{
		std::uint8_t next, twin, origin, face;
	};

	void Scale( float factor );
	int FindSupportVertex( RnVector3 const& direction ) const;
	int FindSupportFace( RnVector3 const& direction ) const;
	int GetSize() const;
	bool IsConsistent() const;

	RnBounds3 bounds;
	float volume;
	RnVector3 centroid;
	float inertia[9];                          // unit density
	int vertexCount;
	RnHullOffset<std::uint8_t> vertexEdges;
	RnHullOffset<RnVector3> vertices;
	int edgeCount;                             // both directions
	RnHullOffset<HalfEdge> edges;
	int faceCount;
	RnHullOffset<std::uint8_t> faceEdges;
	RnHullOffset<RnPlane3> planes;
	std::uint8_t padding06c[4];
	std::uint64_t gameData;
};

// A two-sided triangle stores the variable-length hull payload inline.
class RnTriangleHull
{
public:
	RnTriangleHull( RnVector3 const& a, RnVector3 const& b, RnVector3 const& c );

	RnHull hull;
	std::uint8_t vertexEdges[3];
	RnVector3 vertices[3];
	RnHull::HalfEdge edges[6];
	std::uint8_t faceEdges[2];
	RnPlane3 planes[2];
};

RnHull* rnCreateHull( int count, const RnVector3 *points );
RnHull* rnCreateBox( const RnVector3 &halfExtents );
RnHull* rnCreateBox( const RnVector3 &center, const RnVector3 &halfExtents );
RnHull* rnCreateCylinder( float height, float radius, int sides );
RnHull* rnCreateCone( float height, float baseRadius, float topRadius, int sides );
RnHull* rnCreateConvex( float radius, int count );
RnHull* rnCloneHull( RnHull const* source );
void rnDestroyHull( RnHull* hull );

// Shared storage for construction and DMX loading.
RnHull* rnAllocateHull( int vertexCount, int edgeCount, int faceCount );
