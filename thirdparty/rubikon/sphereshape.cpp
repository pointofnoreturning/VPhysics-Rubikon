//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#include "rubikon/sphereshape.h"
#include "shapecast.h"
#include <cmath>

float RnSphereShape::ComputeVolume() const
{
	return (4 * RnGeometryMath::Pi / 3) * sphere.radius * sphere.radius * sphere.radius;
}

RnBounds3 RnSphereShape::ComputeBounds( const RnTransform& transform ) const
{
	return RnGeometry{ 1, &sphere.center, sphere.radius }.ComputeBounds( transform );
}

RnVector3 RnSphereShape::ComputeCentroid( const RnTransform& transform ) const
{
	return transform.TransformPoint( sphere.center );
}

float RnSphereShape::ComputeOrthographicArea( const RnVector3& ) const
{
	return RnGeometryMath::Pi * sphere.radius * sphere.radius;
}

RnWaterDisplacement RnSphereShape::ComputeWaterDisplacement( const RnPlane3& plane ) const
{
	float r = sphere.radius;
	float distance = sphere.center.Dot( plane.normal ) - plane.distance;
	if ( distance >= r )
		return {};

	if ( distance <= -r )
		return { ComputeVolume(), sphere.center };

	// Submerged spherical cap and its centroid below the sphere center.
	float h = r - distance, remaining = 2*r - h;
	float volume = RnGeometryMath::Pi * h * h * (3*r - h) / 3;
	float depth = remaining * remaining * 3 / (4 * (3*r - h));
	RnVector3 offset = plane.normal * depth;
	return { volume, sphere.center - offset };
}

float RnSphereShape::GetMinMotionRadius() const
{
	return sphere.radius;
}

RnMassProperties RnSphereShape::ComputeMassProperties() const
{
	float mass = ComputeVolume() * material.density;
	RnMat3 inertia = rnSphereInertia( mass, sphere.radius );
	RnMat3 shift = rnSteiner( mass, sphere.center );

	for ( int i = 0; i < 9; ++i )
		inertia.elements[i] += shift.elements[i];

	return { mass, inertia, sphere.center };
}

float RnSphereShape::GetMaxMotionRadius( const RnVector3& point ) const
{
	RnVector3 delta = point - sphere.center;
	return delta.Length() + sphere.radius;
}

RnShape::CastResult RnSphereShape::CastShape( const RnTransform& start, const RnVector3& end, const RnGeometry& geometry,
                                             const RnBounds3&, float maxFraction ) const
{
	return RnShapeCast::CastRoundedShape( GetTOIProxy(), sphere.radius, start, end, geometry, maxFraction );
}

RnShape::CastResult RnSphereShape::CastRay( const RnVector3& start, const RnVector3& end, float maxFraction ) const
{
	return RnShapeCast::CastSphereRay( start, end, sphere.center, sphere.radius, maxFraction, false );
}

void RnSphereShape::GetShapeBuffer( RnShapeBuffer& out ) const
{
	constexpr int slices = 32, rings = 32, pole = slices * rings;
	out.triangleCount = 2 * pole;
	out.triangles.clear();
	out.triangles.Reserve( 3 * out.triangleCount );
	out.vertexCount = pole + 2;
	out.vertices.resize( out.vertexCount );
	out.normals.resize( out.vertexCount );

	auto vertex = [&]( int index, RnVector3 n ) {
		out.normals[index] = n;
		float r = sphere.radius;
		out.vertices[index] = sphere.center + n * r;
	};
	vertex( pole, { -1, 0, 0 } );
	vertex( pole+1, { 1, 0, 0 } );

	for ( int i = 0; i < slices; ++i )
	{
		float angle = i * (-RnGeometryMath::TwoPi) / slices;
		int first = i * rings, next = (first + rings) % pole;

		for ( int j = 0; j < rings; ++j )
		{
			float latitude = (j+1) * RnGeometryMath::Pi / (rings+1) - RnGeometryMath::HalfPi;
			float radial = std::cos( latitude );
			vertex( first+j, { std::sin( latitude ), radial * std::cos( angle ), radial * std::sin( angle ) } );

			int a = first+j, b = next+j;

			if ( j+1 < rings )
				out.triangles.Append( { b, a, b+1, b+1, a, a+1 } );
		}

		out.triangles.Append( { pole, first, next, pole+1, next+rings-1, first+rings-1 } );
	}
}

RnSphereShape::RnSphereShape( RnBody* owner, const RnSphere& value, const RnMaterial& mat, const RnFilter& mask )
	: RnShape( owner, RnShapeType{0}, mat, mask )
	, sphere( value )
{
}

RnSphere RnSphereShape::GetSphere() const
{
	return sphere;
}

RnSphere RnSphereShape::GetSphere( const RnTransform& transform ) const
{
	return { ComputeCentroid( transform ), sphere.radius };
}

RnTOIProxy RnSphereShape::GetTOIProxy() const
{
	return { 1, &sphere.center, sphere.radius, nullptr };
}

RnGJKProxy RnSphereShape::GetGJKProxy() const
{
	return { 1, &sphere.center };
}

RnSphereShape::~RnSphereShape() = default;
