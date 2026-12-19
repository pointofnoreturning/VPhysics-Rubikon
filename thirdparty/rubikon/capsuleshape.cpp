//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#include "capsuleshape.h"
#include "shapecast.h"
#include <algorithm>
#include <cmath>

static RnVector3 Axis( const RnCapsule& c )
{
	return c.endpoints[1] - c.endpoints[0];
}
static RnVector3 Center( const RnCapsule& c )
{
	return (c.endpoints[0] + c.endpoints[1]) * 0.5f;
}

RnBounds3 RnCapsuleShape::ComputeBounds( const RnTransform& transform ) const
{
	return RnGeometry{ 2, capsule.endpoints, capsule.radius }.ComputeBounds( transform );
}

RnVector3 RnCapsuleShape::ComputeCentroid( const RnTransform& transform ) const
{
	return transform.TransformPoint( Center( capsule ) );
}

RnWaterDisplacement RnCapsuleShape::ComputeWaterDisplacement( const RnPlane3& ) const
{
	return {};
}

float RnCapsuleShape::GetMinMotionRadius() const
{
	return capsule.radius;
}

float RnCapsuleShape::ComputeVolume() const
{
	float r = capsule.radius;
	return Axis( capsule ).Length() * RnGeometryMath::Pi * r * r + (4 * RnGeometryMath::Pi / 3) * r * r * r;
}

float RnCapsuleShape::ComputeOrthographicArea( const RnVector3& direction ) const
{
	float r = capsule.radius;
	return Axis( capsule ).Cross( direction ).Length() * (2 * r) + RnGeometryMath::Pi * r * r;
}

float RnCapsuleShape::GetMaxMotionRadius( const RnVector3& point ) const
{
	RnVector3 a = point - capsule.endpoints[0], b = point - capsule.endpoints[1];
	return capsule.radius + std::sqrt( std::max( a.LengthSquared(), b.LengthSquared() ) );
}

RnMassProperties RnCapsuleShape::ComputeMassProperties() const
{
	RnVector3 axis = Axis( capsule ), center = Center( capsule );
	float h = axis.Length(), r = capsule.radius;
	float cylinder = RnGeometryMath::Pi * r * r * h * material.density;
	float caps = (4 * RnGeometryMath::Pi / 3) * r * r * r * material.density;
	RnMat3 local = rnCylinderInertia( cylinder, r, h );
	RnMat3 sphere = rnSphereInertia( caps, r );
	// The two hemispheres are displaced by half the cylinder height.
	float shift = (3 * r + 2 * h) * (caps * 0.125f) * h;

	for ( int i : { 0, 4, 8 } )
		local.elements[i] += sphere.elements[i];

	local.elements[0] += shift;
	local.elements[8] += shift;

	RnQuaternion q = h * h > RnGeometryMath::ZeroThreshold
		? RnGeometryMath::AlignY( axis / h )
		: RnQuaternion{ 0, 0, 0, 1 };
	q = q.Conjugate(); // Rotate the basis by the inverse to obtain rows.
	RnVector3 rows[] = { q.Rotate( { 1, 0, 0 } ), q.Rotate( { 0, 1, 0 } ), q.Rotate( { 0, 0, 1 } ) };
	RnMat3 inertia = rnSteiner( cylinder + caps, center );

	for ( int i = 0; i < 3; ++i )
	{
		RnVector3 scaled{ rows[i].x * local.elements[0], rows[i].y * local.elements[4], rows[i].z * local.elements[8] };

		for ( int j = 0; j < 3; ++j )
			inertia.elements[3*j+i] += scaled.Dot( rows[j] );
	}

	return { cylinder + caps, inertia, center };
}

RnShape::CastResult RnCapsuleShape::CastShape( const RnTransform& start, const RnVector3& end, const RnGeometry& geometry,
                                              const RnBounds3&, float maxFraction ) const
{
	return RnShapeCast::CastRoundedShape( GetTOIProxy(), capsule.radius, start, end, geometry, maxFraction );
}

void RnCapsuleShape::GetShapeBuffer( RnShapeBuffer& out ) const
{
	constexpr int slices = 32, rings = 33, stride = 2 * rings, pole = slices * stride;
	RnVector3 axis = Axis( capsule ), center = Center( capsule );
	float h = axis.Length(), r = capsule.radius;
	RnVector3 x = h*h > RnGeometryMath::ZeroThreshold ? axis / h : RnVector3{ 1, 0, 0 };
	RnVector3 y = std::abs( x.x ) < RnGeometryMath::TangentAxisThreshold
		? RnVector3{ 0, x.z, -x.y }
		: RnVector3{ x.y, -x.x, 0 };
	y /= y.Length();
	RnVector3 z = x.Cross( y );

	out.triangleCount = 2 * pole;
	out.triangles.clear();
	out.triangles.Reserve( 3 * out.triangleCount );
	out.vertexCount = pole + 2;
	out.vertices.resize( out.vertexCount );
	out.normals.resize( out.vertexCount );

	auto pair = [&]( int index, float axial, float u, float v ) {
		for ( int end = 0; end < 2; ++end )
		{
			float a = end ? axial : -axial;
			float offset = a*r + (end ? h : -h)*0.5f;
			out.vertices[index+end] = center + x * offset + y * (u*r) + z * (v*r);
			out.normals[index+end] = x * a + y * u + z * v;
		}
	};

	for ( int i = 0; i < slices; ++i )
	{
		float angle = i * (-RnGeometryMath::TwoPi) / slices;
		int a = i * stride, b = (a + stride) % pole;
		out.triangles.Append( { b, a, b+1, b+1, a, a+1 } );

		for ( int j = 0; j < rings; ++j, a += 2, b += 2 )
		{
			float phi = j * RnGeometryMath::Pi * 0.5f / rings;
			pair( a, std::sin( phi ), std::cos( phi ) * std::cos( angle ), std::cos( phi ) * std::sin( angle ) );

			if ( j + 1 < rings )
				out.triangles.Append( { b+1,a+1,b+3, b+3,a+1,a+3, b,b+2,a, b+2,a+2,a } );
			else
				out.triangles.Append( { pole,a,b, pole+1,b+1,a+1 } );
		}
	}

	pair( pole, 1, 0, 0 );
}

RnShape::CastResult RnCapsuleShape::CastRay( const RnVector3& start, const RnVector3& end, float maxFraction ) const
{
	float h = Axis( capsule ).Length(), r = capsule.radius;
	if ( h < RnGeometryMath::ZeroThreshold )
		return RnShapeCast::CastSphereRay( start, end, Center( capsule ), r, maxFraction, false );

	RnVector3 origin = capsule.endpoints[0];
	RnQuaternion q = RnGeometryMath::AlignY( Axis( capsule ) / h );
	RnQuaternion inverse = q.Conjugate();
	RnVector3 a = inverse.Rotate( start - origin ), b = inverse.Rotate( end - origin );
	RnVector3 d = b - a;
	float radial = d.x*d.x + d.z*d.z;
	float c = a.x*a.x + a.z*a.z - r*r;
	CastResult hit;

	if ( radial < RnGeometryMath::ZeroThreshold )
	{
		if ( c > 0 )
			return {};

		if ( a.y >= 0 && a.y <= h )
			return { 0, {}, {}, -1 };

		if ( a.y < 0 ? d.y <= 0 : d.y >= 0 )
			return {};

		hit = RnShapeCast::CastSphereRay( a, b, { 0, a.y < 0 ? 0 : h, 0 }, r, maxFraction, true );
	}
	else
	{
		float dot = a.x*d.x + a.z*d.z;
		float disc = dot*dot - c*radial;
		if ( disc < 0 )
			return {};

		// The cylinder uses the entry root directly, even for an inside start.
		float t = (-dot - std::sqrt( disc )) / radial;
		if ( t > 1 )
			return {};

		RnVector3 p = a + d * t;
		float axial = h*p.y / (h*h);

		if ( axial < 0 || axial > 1 )
			hit = RnShapeCast::CastSphereRay( a, b, { 0, axial < 0 ? 0 : h, 0 }, r, maxFraction, true );
		else
			hit = { t, p, { p.x/r, 0, p.z/r }, -1 };
	}

	hit.point = origin + q.Rotate( hit.point );
	hit.normal = q.Rotate( hit.normal );
	return hit;
}

RnCapsuleShape::RnCapsuleShape( RnBody* owner, const RnCapsule& value, const RnMaterial& mat, const RnFilter& mask )
	: RnShape( owner, RnShapeType{1}, mat, mask )
	, capsule( value )
{
}

RnCapsule RnCapsuleShape::GetCapsule() const
{
	return capsule;
}

RnCapsule RnCapsuleShape::GetCapsule( const RnTransform& transform ) const
{
	RnCapsule result = capsule;

	for ( RnVector3& point : result.endpoints )
		point = transform.TransformPoint( point );

	return result;
}

RnTOIProxy RnCapsuleShape::GetTOIProxy() const
{
	return { 2, capsule.endpoints, capsule.radius, nullptr };
}

RnGJKProxy RnCapsuleShape::GetGJKProxy() const
{
	return { 2, capsule.endpoints };
}

RnCapsuleShape::~RnCapsuleShape() = default;
