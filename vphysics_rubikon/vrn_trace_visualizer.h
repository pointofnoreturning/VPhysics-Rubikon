//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#pragma once

#include "mathlib/mathlib.h"

class IVDebugOverlay;
class RnHull;
class CShapeCastResult;

class VRnTraceVisualizer
{
public:
	static bool IsRecording();
	static void Shutdown();
	static void Render( IVDebugOverlay* overlay );
	static void RecordBoxCast( const RnHull* hull, const matrix3x4_t& matrix,
		const Vector& start, const Vector& delta, const Vector& extents, float maxFraction,
		bool hit, const CShapeCastResult& result, const Vector& normal,
		const Vector& solverStart, const Vector* solverVertices, int count );
};
