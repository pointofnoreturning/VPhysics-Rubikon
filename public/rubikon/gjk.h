//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#pragma once

#include "rnmath.h"
#include <cstddef>

class RnGJKProxy
{
public:
	RnGJKProxy( int count, const RnVector3* vertices );

	int GetSupport( const RnVector3& direction ) const;

	int count;
	const RnVector3* vertices;
};

struct RnGJKSimplexCache
{
	float metric;
	int count;
	unsigned char indexA[4], indexB[4];
	float weights[4];
};

struct RnGJKQuery
{
	float distance;
	RnVector3 pointA, pointB;
};

RnGJKQuery rnGJK( const RnTransform&, const RnGJKProxy&, const RnTransform&, const RnGJKProxy&,
                  RnGJKSimplexCache&, int maxIterations );
RnGJKQuery rnGJK( const RnTransform&, const RnGJKProxy&, const RnTransform&, const RnGJKProxy&, int maxIterations );
