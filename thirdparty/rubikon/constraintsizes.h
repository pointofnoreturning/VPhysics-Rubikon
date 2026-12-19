//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#pragma once

// Solver records start on 16-byte boundaries, including trailing padding.
template<class T>
constexpr int rnConstraintStride()
{
	return ( sizeof(T) + 15 ) & ~15;
}

extern int gContactConstraintSize;
extern int gDistanceJointConstraintSize;
extern int gPrismaticBlockJointConstraintSize;
extern int gPrismaticJointConstraintSize;
extern int gPulleyJointConstraintSize;
extern int gRevoluteBlockJointConstraintSize;
extern int gRevoluteJointConstraintSize;
extern int gRigidBlockJointConstraintSize;
extern int gRigidJointConstraintSize;
extern int gSphericalJointConstraintSize;
extern int gVehicleJointConstraintSize;
extern int gWheelContactConstraintSize;
extern int gWheelJointConstraintSize;
