//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#include "rubikon/mass.h"

bool RnMassProperties::AreValid() const
{
	if ( mass <= 0 )
		return false;

	const float* m = inertia.elements;
	float determinant = m[0] * (m[4] * m[8] - m[5] * m[7])
		+ m[1] * (m[5] * m[6] - m[8] * m[3])
		+ m[2] * (m[7] * m[3] - m[4] * m[6]);
	// This comparison also accepts unordered comparisons.
	return !( determinant < RnGeometryMath::ZeroThreshold );
}

RnMassProperties rnComputeMassProperties( int triangleCount, int const* indices, int vertexCount,
	RnVector3 const* vertices, float density )
{
	if ( triangleCount <= 0 || !indices || vertexCount <= 0 || !vertices )
		return {};

	float volume6 = 0;
	RnVector3 first{};
	float xx = 0, yy = 0, zz = 0, xy = 0, xz = 0, yz = 0;

	for ( int i = 0; i < triangleCount; ++i, indices += 3 )
	{
		// Each oriented triangle and the origin form a signed tetrahedron.
		const RnVector3& a = vertices[indices[0]];
		const RnVector3& b = vertices[indices[1]];
		const RnVector3& c = vertices[indices[2]];
		float det = a.x * (b.y * c.z - b.z * c.y)
			+ a.y * (b.z * c.x - b.x * c.z)
			+ a.z * (b.x * c.y - b.y * c.x);
		volume6 += det;
		float x = a.x + b.x + c.x;
		float y = a.y + b.y + c.y;
		float z = a.z + b.z + c.z;
		first.x += det * x;
		first.y += det * y;
		first.z += det * z;

		// Second moments scaled by 120, before applying density.
		xx += det * (a.x*a.x + b.x*b.x + c.x*c.x + x*x);
		yy += det * (a.y*a.y + b.y*b.y + c.y*c.y + y*y);
		zz += det * (a.z*a.z + b.z*b.z + c.z*c.z + z*z);
		xy += det * (a.x*a.y + b.x*b.y + c.x*c.y + x*y);
		xz += det * (a.x*a.z + b.x*b.z + c.x*c.z + x*z);
		yz += det * (a.y*a.z + b.y*b.z + c.y*c.z + y*z);
	}

	float mass = density * volume6 / 6.0f;
	float divisor = 4.0f * volume6;
	RnVector3 center{ first.x / divisor, first.y / divisor, first.z / divisor };
	float scale = density / 120.0f;
	RnMat3 inertia{ {
		(yy + zz) * scale, -xy * scale, -xz * scale,
		-xy * scale, (xx + zz) * scale, -yz * scale,
		-xz * scale, -yz * scale, (xx + yy) * scale
	} };
	RnMat3 shift = rnSteiner( mass, center );

	for ( int i = 0; i < 9; ++i )
		inertia.elements[i] -= shift.elements[i];

	return { mass, inertia, center };
}

RnMat3 rnSphereInertia( float mass, float radius )
{
	float moment = mass * 0.4f * radius * radius;
	return { { moment, 0, 0, 0, moment, 0, 0, 0, moment } };
}

RnMat3 rnCylinderInertia( float mass, float radius, float height )
{
	float transverse = (height * height + 3.0f * radius * radius) * mass / 12.0f;
	float axial = mass * 0.5f * radius * radius;
	return { { transverse, 0, 0, 0, axial, 0, 0, 0, transverse } };
}

RnMat3 rnSteiner( float mass, RnVector3 const& offset )
{
	float x = offset.x, y = offset.y, z = offset.z;
	float xy = -mass * x * y, xz = -mass * x * z, yz = -mass * y * z;
	return { {
		mass * (y*y + z*z), xy, xz,
		xy, mass * (z*z + x*x), yz,
		xz, yz, mass * (x*x + y*y)
	} };
}
