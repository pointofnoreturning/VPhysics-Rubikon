//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#pragma once

#include "rubikon/rnmath.h"

class ITraceObject
{
public:
	virtual ~ITraceObject() = default;
	virtual RnVector3 SupportMap( const RnVector3& direction ) const = 0;
};

class CTraceWorldspaceCloud final : public ITraceObject
{
public:
	CTraceWorldspaceCloud( const RnVector3* points, int count )
		: count( count )
		, points( points )
	{
	}
	RnVector3 SupportMap( const RnVector3& direction ) const override;
private:
	int count;
	const RnVector3* points;
};

class CShapeCastResult
{
public:
	float fraction = 1;
	RnVector3 position{}, normal{};
	int reserved = -1;
	bool startSolid = false;
};

bool HullCastBox( CShapeCastResult& result, RnVector3 start, RnVector3 delta,
	RnVector3 extents, const ITraceObject& target );
bool HullCastBox( CShapeCastResult& result, const RnVector3& start, const RnVector3& delta,
	const RnVector3& extents, float maxFraction, const RnVector3* points, int count );
bool HullCastCloud( CShapeCastResult& result, RnVector3 start, RnVector3 delta,
	const ITraceObject& moving, const ITraceObject& target );

struct truncatedcone_t;

class CTraceCone final : public ITraceObject
{
public:
	CTraceCone( const truncatedcone_t& cone, const RnVector3& offset );
	~CTraceCone() override = default;
	RnVector3 SupportMap( const RnVector3& direction ) const override;
private:
	RnVector3 origin, normal;
	float height, theta, radius, sine;
	RnVector3 base;
};

bool TraceBoxAgainstCone( RnVector3 mins, RnVector3 maxs, const truncatedcone_t& cone );
void CastSphereRay( CShapeCastResult& result, const RnVector3& offset,
	const RnVector3& start, const RnVector3& delta, float radius );
void CastCapsuleRay( CShapeCastResult& result, const RnVector3& start,
	const RnVector3& delta, const RnVector3* endpoints, float radius );
void IntersectRayWithCapsule( CShapeCastResult& result, const RnVector3& start,
	const RnVector3& delta, const RnVector3& a, const RnVector3& b, float radius );
