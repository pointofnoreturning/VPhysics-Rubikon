//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#include "rubikon/gjkfeatures.h"
#include "simplex.h"
#include "rubikon/serialize.h"
#include <cfloat>

RnGJKWitness rnResolveFeature( int count, const unsigned char* indices, const RnHull* hull )
{
	using W = RnGJKWitness;

	if ( count == 1 )
		return { W::Vertex, indices[0] };

	if ( count == 2 && !hull )
		return { W::Edge, 0 };

	if ( !hull || count < 2 || count > 3 )
		return { W::Face, -1 };

	const RnHull::HalfEdge* edges = hull->edges.Get();
	int start = hull->vertexEdges.Get()[indices[0]];
	int e = start;

	if ( count == 2 )
	{
		do
		{
			const RnHull::HalfEdge& twin = edges[edges[e].twin];

			if ( twin.origin == indices[1] )
				return { W::Edge, e };

			e = twin.next;
		} while ( e != start );
	}

	// A diagonal of a polygon also identifies a face.
	do
	{
		int face = edges[e].face;
		int first = hull->faceEdges.Get()[face];
		int current = first;
		bool second = false, third = count == 2;
		do
		{
			int origin = edges[current].origin;
			second |= origin == indices[1];

			if ( count == 3 )
				third |= origin == indices[2];

			current = edges[current].next;
		} while ( current != first );

		if ( second && third )
			return { W::Face, face };

		e = edges[edges[e].twin].next;
	} while ( e != start );
	return { W::Face, -1 };
}

RnGJKWitnessPair rnResolveCache( RnGJKSimplexCache cache, const RnHull* a, const RnHull* b )
{
	if ( cache.count < 0 || cache.count > 4 )
		return { { RnGJKWitness::Face, -1 }, { RnGJKWitness::Face, -1 } };

	for ( int i = cache.count - 1; i >= 0; --i )
	{
		if ( cache.weights[i] < 1000 * FLT_EPSILON )
		{
			int last = --cache.count;
			cache.weights[i] = cache.weights[last];
			cache.indexA[i] = cache.indexA[last];
			cache.indexB[i] = cache.indexB[last];
		}
	}

	auto resolve = [&]( unsigned char* indices, const RnHull* hull )
	{
		int n = rnUniqueCount( cache.count, indices );

		if ( cache.count == 3 && indices[0] == indices[1] )
			indices[1] = indices[2];

		return rnResolveFeature( n ? n : 3, indices, hull );
	};
	return { resolve( cache.indexA, a ), resolve( cache.indexB, b ) };
}
