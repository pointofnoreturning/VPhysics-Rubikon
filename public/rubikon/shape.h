//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#pragma once

#include "graphedge.h"
#include "proxy.h"
#include <cstddef>
#include "array.h"

enum class RnShapeType : int { Sphere = 0, Capsule = 1, Hull = 2, Mesh = 3 };
struct RnMaterial
{
	float density, friction, restitution;
};
struct RnFilter
{
	bool Allows( const RnFilter& other ) const;
	bool operator==( const RnFilter& ) const = default;

	unsigned char data[8];
};
class RnBroadphase;
struct RnSweep;
class RnGJKProxy;
class RnTOIProxy;
struct RnMassProperties;
struct RnPlane3;
class RnGeometry;

struct RnWaterDisplacement
{
	float volume;
	RnVector3 center;
};

struct RnShapeBuffer
{
	int triangleCount = 0;
	RnArray<int> triangles;
	int edgeCount = 0;
	RnArray<int> edges;
	int vertexCount = 0;
	RnArray<RnVector3> vertices;
	RnArray<RnVector3> normals;
};

class RnShape : public RnListNode<RnShape>
{
public:
	RnShape( RnBody* owner, RnShapeType kind, RnMaterial const& mat, RnFilter const& mask );
	~RnShape() override;

	struct CastResult
	{
		float fraction = 1;
		RnVector3 point{}, normal{};
		int index = -1;
	};

	virtual float ComputeVolume() const = 0;
	virtual RnBounds3 ComputeBounds( const RnTransform& transform ) const = 0;
	virtual RnVector3 ComputeCentroid( const RnTransform& transform ) const = 0;
	virtual float ComputeOrthographicArea( const RnVector3& direction ) const = 0;
	virtual RnWaterDisplacement ComputeWaterDisplacement( const RnPlane3& plane ) const = 0;
	virtual RnMassProperties ComputeMassProperties() const = 0;
	virtual CastResult CastRay( const RnVector3& start, const RnVector3& end, float maxFraction ) const = 0;
	virtual CastResult CastShape( const RnTransform& start, const RnVector3& end, const RnGeometry& geometry,
	                              const RnBounds3& bounds, float maxFraction ) const = 0;

	virtual void GetShapeBuffer( RnShapeBuffer& out ) const = 0;
	virtual RnGJKProxy GetGJKProxy() const = 0;
	virtual RnTOIProxy GetTOIProxy() const = 0;
	virtual float GetMinMotionRadius() const = 0;
	virtual float GetMaxMotionRadius( const RnVector3& point ) const = 0;

	bool IsSensor() const;
	void SetSensor( bool enabled );
	void SetMaterial( RnMaterial const& value );
	float GetDensity() const;
	void SetDensity( float value );
	float GetFriction() const;
	void SetFriction( float value );
	float GetRestitution() const;
	void SetRestitution( float value );
	void SetFilter( RnFilter const& value );
	void Insert( RnBroadphase* phase, const RnTransform& pose );
	void Update( RnBroadphase* phase, RnTransform const& from, RnTransform const& to );
	void Remove( RnBroadphase* phase );
	float ComputeFallbackTOI( RnSweep const& sweep ) const;

	RnBody* body;
	RnShapeType type;
	bool sensor = false;
	RnMaterial material;
	RnFilter filter;
	RnProxy proxy;
	RnBounds3 bounds;
	const class VRnShapeMaterials* surfaceMaterials = nullptr; // borrowed
};

class RnGeometry
{
public:
	RnBounds3 ComputeBounds( const RnTransform& transform ) const;

	int count;
	const RnVector3* vertices; // Borrowed local points.
	float radius;
};

inline constexpr RnMaterial RnDefaultMaterial{ 0.015625f, 0.6f, 0 };
inline constexpr RnFilter RnDefaultFilter{ {1,0,0,0,255,255,255,255} };
