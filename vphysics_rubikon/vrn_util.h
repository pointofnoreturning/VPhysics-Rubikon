//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#pragma once

#include "rubikon/rnmath.inl"
#include "mathlib/mathlib.h"
#include <algorithm>
#include <cmath>
#include <vector>

inline constexpr float InchesToMetres = RnGeometryMath::MetresPerInch;
inline constexpr float MetresToInches = 1.0f / InchesToMetres;

inline constexpr float SquareMetresToSquareInches = MetresToInches * MetresToInches;

// Rubikon and Source share world units. Unitless copies components without scaling.
namespace VrnToSource
{
inline constexpr float DegreesPerRadian = 180 / RnGeometryMath::Pi;

inline Vector Unitless( RnVector3 v )
{
	return Vector( v.x, v.y, v.z );
}

inline Quaternion Quat( RnQuaternion q )
{
	return Quaternion( q.x, q.y, q.z, q.w );
}

inline void Angle( RnQuaternion q, QAngle& angles )
{
	QuaternionAngles( Quat( q ), angles );
}
}

namespace SourceToVrn
{
inline constexpr float RadiansPerDegree = RnGeometryMath::Pi / 180;

inline RnVector3 Unitless( const Vector& v )
{
	return { v.x, v.y, v.z };
}

inline RnQuaternion Angle( const QAngle& angles )
{
	Quaternion q;
	AngleQuaternion( angles, q );
	return { q.x, q.y, q.z, q.w };
}

inline RnTransform Transform( const matrix3x4_t& matrix )
{
	Vector position;
	Quaternion q;
	MatrixGetColumn( matrix, 3, position );
	MatrixQuaternion( matrix, q );
	return { Unitless( position ), { q.x, q.y, q.z, q.w } };
}
}

namespace VRnMath
{
inline float Bounded( float f )
{
	return std::isfinite( f ) ? std::clamp( f, -1e18f, 1e18f ) : 1e18f;
}

inline RnVector3 Bounded( RnVector3 v )
{
	return { Bounded( v.x ), Bounded( v.y ), Bounded( v.z ) };
}

inline float Fraction( float value, float start, float end )
{
	if ( start == end )
		return value >= end ? 1.f : 0.f;

	return std::clamp( (value - start) / (end - start), 0.f, 1.f );
}

// VectorNormalize
inline float Normalize( Vector& v )
{
#if defined( PLATFORM_INTEL )
	float squared = v.LengthSqr() + 1.0e-10f;
	float inv = _mm_cvtss_f32( _mm_rsqrt_ss( _mm_set_ss( squared ) ) );
	inv *= (3.f - inv*inv*squared) * 0.5f;
	v *= inv;
	return squared * inv;
#else
	return VectorNormalize( v );
#endif
}

inline float Normalize( RnVector3& v )
{
	Vector source = VrnToSource::Unitless( v );
	float length = Normalize( source );
	v = SourceToVrn::Unitless( source );
	return length;
}

inline RnVector3 Normalized( RnVector3 v )
{
	Normalize( v );
	return v;
}
}

template<class T>
inline bool VectorContains( const std::vector<T>& values, const T& value )
{
	return std::find( values.begin(), values.end(), value ) != values.end();
}

template<class Container, class T>
inline void Erase( Container& values, const T& value )
{
	std::erase( values, value );
}
