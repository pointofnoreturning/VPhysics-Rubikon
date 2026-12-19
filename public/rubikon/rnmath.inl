//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#pragma once

#include "rnmath.h"
#include <algorithm>
#include <cfloat>
#include <cmath>

inline RnVector3 RnVector3::Abs() const
{
	return { std::abs( x ), std::abs( y ), std::abs( z ) };
}
inline RnVector3 RnVector3::Min( RnVector3 b ) const
{
	return { std::min( x, b.x ), std::min( y, b.y ), std::min( z, b.z ) };
}
inline RnVector3 RnVector3::Max( RnVector3 b ) const
{
	return { std::max( x, b.x ), std::max( y, b.y ), std::max( z, b.z ) };
}
inline bool RnVector3::Exceeds( RnVector3 b ) const
{
	return x > b.x || y > b.y || z > b.z;
}

inline float RnVector3::Dot( RnVector3 b ) const
{
	return x * b.x + y * b.y + z * b.z;
}
inline RnVector3 RnVector3::Cross( RnVector3 b ) const
{
	return { y * b.z - z * b.y, z * b.x - x * b.z, x * b.y - y * b.x };
}

inline float RnVector3::LengthSquared() const
{
	return Dot( *this );
}
inline float RnVector3::Length() const
{
	return std::sqrt( LengthSquared() );
}

inline RnVector3 RnVector3::Unit() const
{
	float squared = LengthSquared();
	if ( squared <= RnGeometryMath::ZeroThreshold )
		return {};

	return *this / std::sqrt( squared );
}

// Unlike Unit, also use the fallback for unordered lengths.
inline RnVector3 RnVector3::UnitOr( RnVector3 fallback ) const
{
	float squared = LengthSquared();
	return squared > RnGeometryMath::ZeroThreshold ? *this / std::sqrt( squared ) : fallback;
}

inline RnVector3 RnVector3::Lerp( RnVector3 b, float t ) const
{
	return *this * (1 - t) + b * t;
}

inline float RnQuaternion::Dot( RnQuaternion b ) const
{
	return x * b.x + y * b.y + z * b.z + w * b.w;
}

inline float RnQuaternion::LengthSquared() const
{
	return Dot( *this );
}

inline float RnQuaternion::Length() const
{
	return std::sqrt( LengthSquared() );
}

inline RnQuaternion RnQuaternion::Unit() const
{
	float length = Length();
	if ( length == 0 )
		return {};

	return { x / length, y / length, z / length, w / length };
}

inline RnQuaternion RnQuaternion::Conjugate() const
{
	return { -x, -y, -z, w };
}

inline RnVector3 RnQuaternion::Rotate( RnVector3 v ) const
{
	RnVector3 axis{ x, y, z };
	RnVector3 delta = axis.Cross( axis.Cross( v ) + w * v );
	return v + (delta + delta);
}

inline void RnQuaternion::RotationRows( RnVector3 (&rows)[3] ) const
{
	rows[0] = { 1 - 2*(y*y + z*z), 2*(x*y - z*w), 2*(x*z + y*w) };
	rows[1] = { 2*(x*y + z*w), 1 - 2*(x*x + z*z), 2*(y*z - x*w) };
	rows[2] = { 2*(x*z - y*w), 2*(y*z + x*w), 1 - 2*(x*x + y*y) };
}

inline RnVector3 RnTransform::TransformPoint( RnVector3 point ) const
{
	return orientation.Rotate( point ) + position;
}

inline RnVector3 RnTransform::InverseRotate( RnVector3 v ) const
{
	return orientation.Conjugate().Rotate( v );
}

inline RnVector3 RnTransform::InverseTransformPoint( RnVector3 point ) const
{
	return InverseRotate( point - position );
}

inline RnVector3 operator*( const RnMat3& matrix, RnVector3 v )
{
	const float (&m)[9] = matrix.elements;
	return { m[0]*v.x + m[3]*v.y + m[6]*v.z,
			 m[1]*v.x + m[4]*v.y + m[7]*v.z,
			 m[2]*v.x + m[5]*v.y + m[8]*v.z };
}

// A row vector times a column-major matrix. Rotated inertia tensors can
// differ by a few ulps across the diagonal even when the input is symmetric.
inline RnVector3 operator*( RnVector3 v, const RnMat3& matrix )
{
	const float (&m)[9] = matrix.elements;
	return { v.Dot( { m[0], m[1], m[2] } ),
	         v.Dot( { m[3], m[4], m[5] } ),
	         v.Dot( { m[6], m[7], m[8] } ) };
}

inline RnQuaternion operator*( RnQuaternion a, RnQuaternion b )
{
	RnVector3 x{ a.x, a.y, a.z }, y{ b.x, b.y, b.z };
	RnVector3 v = x.Cross( y ) + y * a.w + x * b.w;
	return { v.x, v.y, v.z, a.w*b.w - x.Dot( y ) };
}

inline RnQuaternion& operator*=( RnQuaternion& a, RnQuaternion b )
{
	return a = a * b;
}

namespace RnGeometryMath
{
inline float Component( RnVector3 v, int axis )
{
	return axis == 0 ? v.x : axis == 1 ? v.y : v.z;
}

inline RnMat3 InverseColumns( RnVector3 a, RnVector3 b, RnVector3 c )
{
	RnVector3 x = b.Cross( c ), y = c.Cross( a ), z = a.Cross( b );
	float det = a.Dot( x );

	if ( std::fabs( det ) <= RnGeometryMath::ZeroThreshold )
		return {};

	return { { x.x/det, y.x/det, z.x/det, x.y/det, y.y/det, z.y/det, x.z/det, y.z/det, z.z/det } };
}

inline RnQuaternion AdvanceRotation( RnQuaternion q, RnVector3 rotation, bool local )
{
	float angle = rotation.Length();
	// The small-angle cutoff is the fourth root of FLT_EPSILON.
	RnVector3 delta = angle >= 0.018581361f ? rotation / angle * std::sin( angle * 0.5f )
	                                      : rotation * (0.5f + angle*angle / 48.0f);

	float cosine = std::cos( angle * 0.5f );
	RnVector3 axis{ q.x, q.y, q.z };
	RnVector3 xyz = local ? axis.Cross( delta ) + delta * q.w + axis * cosine
	                    : delta.Cross( axis ) + axis * cosine + delta * q.w;

	float w = q.w * cosine - delta.Dot( axis );
	float squared = xyz.LengthSquared() + w*w;
	if ( squared <= RnGeometryMath::ZeroThreshold )
		return {};

	float length = std::sqrt( squared );
	return { xyz.x / length, xyz.y / length, xyz.z / length, w / length };
}

inline RnQuaternion AlignZ( RnVector3 axis )
{
	RnVector3 mid = (axis + RnVector3{ 0, 0, 1 }) * 0.5f;

	if ( mid.LengthSquared() <= RnGeometryMath::ZeroThreshold )
		return { 0, 1, 0, 0 };

	return RnQuaternion{ -mid.y, mid.x, 0, mid.z }.Unit();
}

inline RnQuaternion AlignY( RnVector3 unit )
{
	RnVector3 half = (unit + RnVector3{ 0, 1, 0 }) * 0.5f;

	if ( half.LengthSquared() <= RnGeometryMath::ZeroThreshold )
		return { 0, 0, -1, 0 };

	float length = std::sqrt( half.x*half.x + half.z*half.z + half.y*half.y );
	return { half.z / length, 0, -half.x / length, half.y / length };
}

// Express the source frame in target coordinates using inverse(target) * source.
inline RnTransform RelativeTransform( RnTransform const& source, RnTransform const& target )
{
	RnQuaternion p = target.orientation;
	RnQuaternion q = source.orientation;
	RnQuaternion inverse = p.Conjugate();
	return { inverse.Rotate( source.position - target.position ),
		{ p.w*q.x - p.x*q.w - p.y*q.z + p.z*q.y,
		  p.w*q.y - p.y*q.w - p.z*q.x + p.x*q.z,
		  p.w*q.z - p.z*q.w - p.x*q.y + p.y*q.x,
		  p.x*q.x + p.y*q.y + p.z*q.z + p.w*q.w } };
}

inline RnVector3 RotationDelta( RnQuaternion from, RnQuaternion to )
{
	RnQuaternion q = from.Conjugate() * to;
	RnVector3 axis{q.x,q.y,q.z};
	float angle = std::copysign( 2 * std::atan2( axis.Length(), std::abs(q.w) ), q.w );
	return axis.Unit() * angle;
}
}

// Basis columns to quaternion in InitialiseSliding and AddWheelJoint.
inline RnQuaternion rnQuaternionFromBasis( RnVector3 x, RnVector3 y, RnVector3 z )
{
	float trace = x.x + y.y + z.z;
	if ( trace >= 0 )
		return RnQuaternion{ y.z-z.y, z.x-x.z, x.y-y.x, trace+1 }.Unit();

	if ( x.x > y.y && x.x > z.z )
		return RnQuaternion{ x.x-y.y-z.z+1, x.y+y.x, x.z+z.x, y.z-z.y }.Unit();

	if ( y.y > z.z )
		return RnQuaternion{ x.y+y.x, y.y-z.z-x.x+1, y.z+z.y, z.x-x.z }.Unit();

	return RnQuaternion{ x.z+z.x, y.z+z.y, z.z-x.x-y.y+1, x.y-y.x }.Unit();
}
