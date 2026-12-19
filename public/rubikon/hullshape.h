//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#pragma once

#include "serialize.h"
#include "mass.h"
#include "shape.h"
#include "toi.h"

class RnHullShape : public RnShape
{
public:
	RnHullShape( RnBody* owner, RnHull* hull, const RnMaterial& mat, const RnFilter& mask );
	~RnHullShape() override;

	RnHull* GetHull() const
	{
		return hull;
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

private:
	RnHull* hull; // Borrowed.
};

float rnClipTriangle( RnVector3& moment, const RnVector3& origin, const RnVector3& a,
                      const RnVector3& b, const RnVector3& c, float da, float db, float dc );
