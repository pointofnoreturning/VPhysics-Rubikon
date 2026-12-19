//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#pragma once

#include "rubikon/rnmath.h"
#include <cstddef>
#include <cstring>
#include <emmintrin.h>

namespace RnQuerySIMD
{
using Vector = __m128;

inline Vector Load( RnVector3 v )
{
	return _mm_set_ps( 0, v.z, v.y, v.x );
}
inline RnVector3 Store( Vector v )
{
	RnVector3 result;
	std::memcpy( &result, &v, sizeof(result) );
	return result;
}

inline Vector Add( Vector a, Vector b )
{
	return _mm_add_ps( a, b );
}
inline Vector Sub( Vector a, Vector b )
{
	return _mm_sub_ps( a, b );
}
inline Vector Neg( Vector v )
{
	return _mm_sub_ps( _mm_setzero_ps(), v );
}
inline Vector Scale( Vector v, float s )
{
	return _mm_mul_ps( v, _mm_set1_ps(s) );
}
inline Vector Divide( Vector a, Vector b )
{
	return _mm_div_ps( a, b );
}
inline Vector Max( Vector a, Vector b )
{
	return _mm_max_ps( a, b );
}
inline Vector Midpoint( Vector a, Vector b )
{
	return Scale( Add(a, b), 0.5f );
}
inline float MinFraction( Vector v, float limit )
{
	return _mm_cvtss_f32( _mm_min_ps( v, _mm_set1_ps(limit) ) );
}

inline Vector YZX( Vector v )
{
	return _mm_shuffle_ps( v, v, _MM_SHUFFLE(3,0,2,1) );
}
inline Vector ZXY( Vector v )
{
	return _mm_shuffle_ps( v, v, _MM_SHUFFLE(3,1,0,2) );
}
inline Vector Abs( Vector v )
{
	return Max( Neg(v), v );
}

inline Vector Cross( Vector a, Vector b )
{
	return _mm_sub_ps( _mm_mul_ps( YZX(a), ZXY(b) ), _mm_mul_ps( ZXY(a), YZX(b) ) );
}

inline Vector CrossExtent( Vector edge, Vector half )
{
	Vector d = Abs( edge );
	return _mm_add_ps( _mm_mul_ps( YZX(d), ZXY(half) ), _mm_mul_ps( ZXY(d), YZX(half) ) );
}

inline Vector Dot( Vector a, Vector b )
{
	Vector p = _mm_mul_ps( a, b );
	Vector x = _mm_shuffle_ps( p, p, 0x00 );
	Vector y = _mm_shuffle_ps( p, p, 0x55 );
	Vector z = _mm_shuffle_ps( p, p, 0xaa );
	return _mm_add_ps( _mm_add_ps( x, y ), z );
}

// Transpose the three vectors to put one dot product in each XYZ lane.
inline Vector Dot3( Vector a, Vector b, Vector c, RnVector3 direction )
{
	Vector w = _mm_setzero_ps();
	_MM_TRANSPOSE4_PS( a, b, c, w );
	return Add( Add( Scale(a, direction.x), Scale(b, direction.y) ), Scale(c, direction.z) );
}

inline bool AnyNegative( Vector v )
{
	return ( _mm_movemask_ps( _mm_cmplt_ps( v, _mm_setzero_ps() ) ) & 7 ) != 0;
}

inline bool AnyNonNegative( Vector v )
{
	return ( _mm_movemask_ps( _mm_cmple_ps( _mm_setzero_ps(), v ) ) & 7 ) != 0;
}

inline bool AnyNonPositive( Vector v )
{
	return ( _mm_movemask_ps( _mm_cmple_ps( v, _mm_setzero_ps() ) ) & 7 ) != 0;
}

inline bool AllNonPositive( Vector v )
{
	return ( _mm_movemask_ps( _mm_cmple_ps( v, _mm_setzero_ps() ) ) & 7 ) == 7;
}

inline bool AnyPositive( Vector v )
{
	return ( _mm_movemask_ps( _mm_cmplt_ps( _mm_setzero_ps(), v ) ) & 7 ) != 0;
}

struct Bounds
{
	Vector mins, maxs;

	bool Overlaps( Bounds other ) const
	{
		Vector gap = _mm_max_ps( _mm_sub_ps( mins, other.maxs ), _mm_sub_ps( other.mins, maxs ) );
		return AllNonPositive( gap );
	}
};

// Both node layouts store an integer in lane W. VM_MASK3
// clears it before floating-point operations, even for a leaf's -1 index.
template<class Node>
inline Bounds NodeBounds( const Node& node )
{
	Bounds b;
	std::memcpy( &b, &node, sizeof(b) );
	Vector mask = _mm_castsi128_ps( _mm_set_epi32( 0, -1, -1, -1 ) );
	return { _mm_and_ps( b.mins, mask ), _mm_and_ps( b.maxs, mask ) };
}

inline Bounds TriangleBounds( Vector a, Vector b, Vector c )
{
	return { _mm_min_ps( a, _mm_min_ps( b, c ) ), _mm_max_ps( a, _mm_max_ps( b, c ) ) };
}

struct SweepBox
{
	Vector start, delta, half;
	Bounds segment;

	SweepBox( RnVector3 origin, RnVector3 direction, RnVector3 extent, float fraction )
		: start( Load(origin) )
		, delta( Load(direction) )
		, half( Load(extent) )
	{
		Clip( fraction );
	}

	void Clip( float fraction )
	{
		Vector end = _mm_add_ps( start, _mm_mul_ps( delta, _mm_set1_ps(fraction) ) );
		segment = { _mm_min_ps( start, end ), _mm_max_ps( start, end ) };
	}

	Bounds Expand( Bounds box ) const
	{
		return { _mm_sub_ps( box.mins, half ), _mm_add_ps( box.maxs, half ) };
	}

	// Test the box axes first, then the
	// three cross products of the direction with those axes.
	bool Intersects( Bounds node ) const
	{
		Bounds box = Expand( node );
		if ( !segment.Overlaps( box ) )
			return false;

		Vector center = Midpoint( box.mins, box.maxs );
		Vector distance = Abs( Cross( delta, _mm_sub_ps( start, center ) ) );
		Vector radius = CrossExtent( delta, _mm_sub_ps( box.maxs, center ) );
		return AllNonPositive( _mm_sub_ps( distance, radius ) );
	}
};
}
