//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#pragma once

#include "rubikon/rnmath.inl"

namespace RnSolverMath
{
// Each velocity pair stores linear velocity followed by angular velocity.
inline RnVector3 RelativeVelocity( const RnVector3* a, const RnVector3* b, RnVector3 rA, RnVector3 rB )
{
	return b[0] + b[1].Cross( rB ) - (a[0] + a[1].Cross( rA ));
}
}
