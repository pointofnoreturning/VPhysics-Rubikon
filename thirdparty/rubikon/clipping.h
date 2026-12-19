//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#pragma once

#include "rubikon/sat.h"

RnFeaturePair rnMakePair( RnFeatureType inType, int inIndex, RnFeatureType outType, int outIndex );
RnFeaturePair rnFlipPair( RnFeaturePair pair );
bool rnClipSegment( RnClipVertex* segment, RnPlane3 const& plane );
void rnBuildSegment( RnClipVertex* segment, RnCapsule const& capsule );
void rnBuildSegment( RnClipVertex* segment, RnTransform const& frame, RnCapsule const& capsule );
bool rnClipSegment( RnClipVertex* segment, RnTransform const& frame, RnHull const* hull, int face );
void rnBuildPolygon( RnArray<RnClipVertex>& out, RnTransform const& frame, RnHull const* hull, int face, RnPlane3 const& reference );
void rnClipPolygon( RnArray<RnClipVertex>& out, RnArray<RnClipVertex> const& input, RnPlane3 const& side, int edge, RnPlane3 const& reference );
void rnCullPolygon( RnArray<RnClipVertex>& polygon, RnPlane3 const& plane, bool flip, float maxDistance );
