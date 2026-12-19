//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#pragma once

#include "rubikon/gjk.h"

class RnGJKSimplex
{
public:
	RnGJKSimplex();

	struct Vertex
	{
		int indexA, indexB;
		RnVector3 pointA, pointB, difference;
	};

	int GetVertexCount() const;
	Vertex* GetVertex( int i );
	const Vertex* GetVertex( int i ) const;
	bool IsEmpty() const;
	RnVector3 GetClosestPoint() const;
	RnVector3 GetSearchDirection() const;
	bool AddVertex( int i, const RnVector3& a, int j, const RnVector3& b );
	void BuildWitnessPoints( RnVector3& a, RnVector3& b ) const;
	float GetMetric() const;
	void ReadCache( const RnTransform&, const RnGJKProxy&, const RnTransform&, const RnGJKProxy&,
	                const RnGJKSimplexCache& );
	void WriteCache( RnGJKSimplexCache& cache ) const;
	bool CheckCache( int i, int j ) const;
	bool Solve1();
	bool Solve2();
	bool Solve3();
	bool Solve4();
	bool Solve();

private:
	bool Reduce( int dimension );

public:
	int count;
	float weights[4];
	Vertex vertices[4];
	RnGJKSimplexCache previous;
};

int rnUniqueCount( int count, const unsigned char* indices );
bool rnCheckFastEdges( const RnTransform&, const RnVector3&, const RnTransform&, const RnVector3&, const RnVector3& );
