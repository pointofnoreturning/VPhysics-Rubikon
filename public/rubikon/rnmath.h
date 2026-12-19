//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#pragma once

#include <cfloat>
#include <numbers>

namespace RnGeometryMath
{

constexpr float LinearSlop = 1.f / 32; // inches
constexpr float HullRadius = 2 * LinearSlop;
constexpr float MetresPerInch = 0.0254f;
constexpr float SquareMetresPerSquareInch = MetresPerInch * MetresPerInch;
constexpr float CubicMetresPerCubicInch = SquareMetresPerSquareInch * MetresPerInch;
constexpr float TangentAxisThreshold = 0.57735002f; // 1/sqrt(3)
constexpr float SinHalfContactAngle = 0.1305262f; // sin(15 degrees / 2)
constexpr float CosHalfContactAngle = 0.99144489f; // cos(15 degrees / 2)

constexpr float Pi = std::numbers::pi_v<float>;
constexpr float TwoPi = 2 * Pi;
constexpr float HalfPi = Pi / 2;

inline constexpr float ZeroThreshold = 1000 * FLT_MIN;
inline constexpr float ZeroThresholdUpper = 1.1754944e-35f; // Next representable float above ZeroThreshold

inline float ReciprocalOrZero( float k )
{
	return k*k > ZeroThreshold ? 1/k : 0;
}

constexpr float Radians( float degrees )
{
	return (degrees / 180) * Pi;
}

}

// These math types are packed in four-byte units.
struct RnVector3
{
	float x, y, z;

	RnVector3 Abs() const;
	RnVector3 Min( RnVector3 b ) const;
	RnVector3 Max( RnVector3 b ) const;
	bool Exceeds( RnVector3 b ) const;
	float Dot( RnVector3 b ) const;
	RnVector3 Cross( RnVector3 b ) const;
	float LengthSquared() const;
	float Length() const;
	RnVector3 Unit() const;
	RnVector3 UnitOr( RnVector3 fallback ) const;
	RnVector3 Lerp( RnVector3 b, float t ) const;
};

constexpr RnVector3 operator+( RnVector3 a, RnVector3 b )
{
	return { a.x + b.x, a.y + b.y, a.z + b.z };
}
constexpr RnVector3 operator-( RnVector3 a, RnVector3 b )
{
	return { a.x - b.x, a.y - b.y, a.z - b.z };
}
constexpr RnVector3 operator*( RnVector3 a, float b )
{
	return { a.x * b, a.y * b, a.z * b };
}
constexpr RnVector3 operator/( RnVector3 a, float b )
{
	return { a.x / b, a.y / b, a.z / b };
}
constexpr RnVector3 operator-( RnVector3 v )
{
	return { -v.x, -v.y, -v.z };
}
constexpr RnVector3 operator*( float s, RnVector3 v )
{
	return v * s;
}

constexpr RnVector3& operator+=( RnVector3& a, RnVector3 b )
{
	return a = a + b;
}
constexpr RnVector3& operator-=( RnVector3& a, RnVector3 b )
{
	return a = a - b;
}
constexpr RnVector3& operator*=( RnVector3& a, float b )
{
	return a = a * b;
}
constexpr RnVector3& operator/=( RnVector3& a, float b )
{
	return a = a / b;
}

struct RnQuaternion
{
	float x, y, z, w;

	float Dot( RnQuaternion b ) const;
	float LengthSquared() const;
	float Length() const;
	RnQuaternion Unit() const;
	RnQuaternion Conjugate() const;
	RnVector3 Rotate( RnVector3 v ) const;
	void RotationRows( RnVector3 (&rows)[3] ) const;
};
struct RnTransform
{
	RnVector3 position;
	RnQuaternion orientation;

	RnVector3 TransformPoint( RnVector3 point ) const;
	RnVector3 InverseRotate( RnVector3 v ) const;
	RnVector3 InverseTransformPoint( RnVector3 point ) const;
};
struct RnBounds3
{
	RnVector3 mins, maxs;
};

// Column-major. Joint angular responses multiply by columns.
struct RnMat3
{
	float elements[9];
};

void rnInvert( float* inverse, float* matrix, int size, int stride );
