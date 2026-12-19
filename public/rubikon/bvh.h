//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#pragma once

#include "array.h"
#include "rnmath.h"
#include "serializehelpers.h"
#include <cstddef>

class alignas(16) RnBVHNode
{
public:
	bool IsLeaf() const
	{
		return ( packed & 3 ) == 3;
	}
	std::uint32_t Value() const
	{
		return packed >> 2;
	}
	int GetHeight() const;

	RnVector3 mins;
	std::uint32_t packed; // Low bits: axis or 3 for leaf. Upper bits: right delta or triangle count.
	RnVector3 maxs;
	std::uint32_t firstTriangle;
};

class RnBVH
{
public:
	struct alignas(16) Vertex
	{
		RnVector3 position;
	};
	struct Triangle
	{
		int indices[3];
	};

	void Scale( const RnVector3& scale );
	int GetSize() const;
	bool IsConsistent() const;

	RnBounds3 bounds;
	int nodeCount;
	RnRelativeOffset<RnBVHNode> nodes;
	int vertexCount;
	RnRelativeOffset<Vertex> vertices;
	int triangleCount;
	RnRelativeOffset<Triangle> triangles;
	std::uint8_t padding030[16];
};

struct RnPrimitve
{
	int triangle;
	RnBounds3 bounds;
};

struct RnSplit
{
	int axis, leftCount;
	RnBounds3 left, right;
};

class RnBVHBuilder
{
public:
	RnSplit SplitOptimal( int count, RnPrimitve* items ) const;
	RnSplit SplitHalf( int count, RnPrimitve* items ) const;
	bool ValidateSplit( int count, RnPrimitve* items, const RnSplit& split ) const;
	int BuildTree( RnArray<RnBVHNode>& nodes, int count, RnPrimitve* items ) const;
	int Run( RnArray<RnBVHNode>& nodes, int count, RnPrimitve* items );

	RnPrimitve* base;
};

RnBVH* rnCreateBVH( int vertexCount, const RnVector3* vertices, int triangleCount, const int* indices );
RnBVH* rnCreateGrid( int radius, float spacing, float height );
RnBVH* rnCreateTorus( int rings, int segments, float majorRadius, float minorRadius );
RnBVH* rnCloneBVH( const RnBVH* source );
void rnDestroyBVH( RnBVH* mesh );

// Shared storage for construction and DMX loading.
RnBVH* rnAllocateBVH( int nodeCount, int vertexCount, int triangleCount );
