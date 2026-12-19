//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#pragma once

#include "rubikon/rnmath.h"
#include <cstddef>

class RnClosestApproachResult
{
public:
	bool IsNormalized() const;

	RnVector3 pointA;
	float fractionA;
	RnVector3 pointB;
	float fractionB;
};

void rnClosestApproachLines( RnClosestApproachResult& out, RnVector3 const& a, RnVector3 const& u, RnVector3 const& b, RnVector3 const& v );
void rnClosestApproachSegments( RnClosestApproachResult& out, RnVector3 const& a, RnVector3 const& endA, RnVector3 const& b, RnVector3 const& endB );
RnVector3 rnClosestPointOnSegment( RnVector3 const& a, RnVector3 const& b, RnVector3 const& point );
RnVector3 rnClosestPointOnTriangle( RnVector3 const& a, RnVector3 const& b, RnVector3 const& c, RnVector3 const& point );
float rnIntersectSegmentTriangle( RnVector3 const& start, RnVector3 const& end, RnVector3 const& a, RnVector3 const& b, RnVector3 const& c );
float rnIntersectSegmentSphere( RnVector3 const& start, RnVector3 const& end, RnVector3 const& center, float radius );
