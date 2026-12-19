//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#pragma once

#include "bvh.h"
#include "serialize.h"
#include "world.h"
#include "mass.h"
#include "shape.h"
#include "toi.h"

class RnMeshShape : public RnShape
{
public:
	RnMeshShape( RnBody* owner, RnBVH* mesh, const RnMaterial& mat, const RnFilter& mask );
	~RnMeshShape() override;

	const RnBVH* GetMesh() const
	{
		return mesh;
	}
	float ComputeVolume() const override;
	RnBounds3 ComputeBounds( const RnTransform& transform ) const override;
	RnVector3 ComputeCentroid( const RnTransform& transform ) const override;
	float ComputeOrthographicArea( const RnVector3& direction ) const override;
	RnWaterDisplacement ComputeWaterDisplacement( const RnPlane3& plane ) const override;
	RnMassProperties ComputeMassProperties() const override;
	CastResult CastRay( const RnVector3& start, const RnVector3& end, float maxFraction ) const override;
	CastResult CastShape( const RnTransform& start, const RnVector3& end, const RnGeometry& geometry,
	                      const RnBounds3& bounds, float maxFraction ) const override;
	void GetShapeBuffer( RnShapeBuffer& out ) const override;
	RnGJKProxy GetGJKProxy() const override;
	RnTOIProxy GetTOIProxy() const override;
	float GetMinMotionRadius() const override;
	float GetMaxMotionRadius( const RnVector3& point ) const override;
	void GetTriangle( RnVector3* out, int index ) const;
	void GetTriangle( RnVector3* out, const RnTransform& transform, int index ) const;
	void Query( RnArray<int>& out, const RnBounds3& bounds ) const;

private:
	RnBVH* mesh; // Borrowed.
};
