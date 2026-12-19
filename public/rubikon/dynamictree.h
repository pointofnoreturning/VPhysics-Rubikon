//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#pragma once

#include "pool.h"
#include "graphedge.h"
#include <cstddef>
#include "array.h"
#include <vector>

class RnVehicleBodies;
class RnGeometry;

struct RnDynamicTreeNode
{
	bool IsLeaf() const
	{
		return child1 == -1;
	}
	RnBounds3 Bounds() const
	{
		return { mins, maxs };
	}

	union { RnVector3 mins; int nextFree; };
	int child1;
	RnVector3 maxs;
	int child2;
	int parent, height;
	void* userData;
};

struct RnQueryCallback
{
	RnArray<RnShape*>* results;
};

struct RnFilteredQueryCallback
{
	RnArray<RnShape*>* results;
	unsigned int category, mask;
};

struct RnRayCastCallback
{
	RnBody* body = nullptr;
	RnShape* shape = nullptr;
	float fraction = 1;
	RnVector3 point{}, normal{};
	int index = -1;
};

struct RnShapeCastCallback : RnRayCastCallback
{
};

class RnFilteredRayCastCallback : public RnRayCastCallback
{
public:
	float operator()( void* data, const RnVector3& start, const RnVector3& end, float fraction );

	unsigned int category = ~0u, mask = ~0u;
};

class RnFilteredShapeCastCallback : public RnShapeCastCallback
{
public:
	float operator()( void* data, const RnTransform& start, const RnVector3& end,
	                  const RnGeometry& geometry, const RnBounds3& bounds, float fraction );

	unsigned int category = ~0u, mask = ~0u;
};

class RnWheelCastCallback : public RnFilteredShapeCastCallback
{
public:
	const RnVehicleBodies* vehicle = nullptr;
};

struct VRnFluidShapeCollector : RnShapeCastCallback
{
	std::vector<RnShape*>* results;
};

class RnDynamicTree
{
public:
	RnDynamicTree();

	int GetHeight() const;
	int GetMaxBalance() const;
	float GetArea() const;
	float GetAreaRatio() const;
	RnBounds3 GetBounds() const;
	int CreateProxy( const RnBounds3& bounds, void* data );
	bool MoveProxy( int leaf, const RnBounds3& bounds );
	void* DestroyProxy( int leaf );
	void Validate( int index ) const;

	void Query( RnArray<int>& indices, const RnBounds3& bounds ) const;
	void Query( const RnBounds3& bounds, RnQueryCallback& callback ) const;
	void Query( const RnBounds3& bounds, RnFilteredQueryCallback& callback ) const;
	float CastRay( const RnVector3& start, const RnVector3& end, float fraction, RnRayCastCallback& callback ) const;

	float CastRay( const RnVector3& start, const RnVector3& end, float fraction, RnFilteredRayCastCallback& callback ) const;

	float CastShape( const RnTransform& start, const RnVector3& end, const RnGeometry& geometry,
	                 const RnBounds3& bounds, float fraction, RnShapeCastCallback& callback ) const;
	float CastShape( const RnTransform& start, const RnVector3& end, const RnGeometry& geometry,
	                 const RnBounds3& bounds, float fraction, RnFilteredShapeCastCallback& callback ) const;
	float CastShape( const RnTransform& start, const RnVector3& end, const RnGeometry& geometry,
	                 const RnBounds3& bounds, float fraction, VRnFluidShapeCollector& callback ) const;
	float CastShape( const RnTransform& start, const RnVector3& end, const RnGeometry& geometry,
	                 const RnBounds3& bounds, float fraction, RnWheelCastCallback& callback ) const;

private:
	int FindBestSibling( const RnBounds3& bounds ) const;
	void Rotate( int index );
	void AdjustAncestors( int index, bool rotate );
	void RemoveLeaf( int leaf );
	void InsertLeaf( int leaf, bool rotate );

public:
	int root = -1;
	int proxyCount = 0;
	RnPool<RnDynamicTreeNode> pool;
};
