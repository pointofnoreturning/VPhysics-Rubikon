//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#pragma once

#include "gjk.h"

class RnHull;

struct RnGJKWitness
{
	enum Kind { Vertex, Edge, Face } kind;
	int index;
};

struct RnGJKWitnessPair
{
	RnGJKWitness a, b;
};

RnGJKWitness rnResolveFeature( int count, const unsigned char* indices, const RnHull* hull );
RnGJKWitnessPair rnResolveCache( RnGJKSimplexCache cache, const RnHull* a, const RnHull* b );
