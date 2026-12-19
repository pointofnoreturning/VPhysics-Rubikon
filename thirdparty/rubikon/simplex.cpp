//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#include "simplex.h"
#include "rubikon/rnmath.inl"
#include <cfloat>
#include <cmath>

RnGJKSimplex::RnGJKSimplex()
	: count(0)
	, weights{}
	, vertices{}
	, previous{}
{
}
int RnGJKSimplex::GetVertexCount() const
{
	return count;
}
RnGJKSimplex::Vertex* RnGJKSimplex::GetVertex( int i )
{
	return vertices + i;
}
const RnGJKSimplex::Vertex* RnGJKSimplex::GetVertex( int i ) const
{
	return vertices + i;
}
bool RnGJKSimplex::IsEmpty() const
{
	return count == 0;
}

RnVector3 RnGJKSimplex::GetClosestPoint() const
{
	if ( count == 1 )
		return vertices[0].difference;

	RnVector3 p{};

	for ( int i = 0; i < count; ++i )
		p += vertices[i].difference * weights[i];

	return p;
}

RnVector3 RnGJKSimplex::GetSearchDirection() const
{
	if ( count < 1 || count > 3 )
		return {};

	RnVector3 a = vertices[0].difference;

	if ( count == 1 )
		return -a;

	RnVector3 ab = vertices[1].difference - a;

	if ( count == 2 )
		return ab.Cross( -a ).Cross( ab );

	RnVector3 n = ab.Cross( vertices[2].difference - a );
	return a.Dot( n ) < 0 ? n : -n;
}

bool RnGJKSimplex::AddVertex( int i, const RnVector3& a, int j, const RnVector3& b )
{
	if ( count == 4 || CheckCache( i, j ) )
		return false;

	vertices[count++] = { i, j, a, b, b - a };
	return true;
}

void RnGJKSimplex::BuildWitnessPoints( RnVector3& a, RnVector3& b ) const
{
	if ( count == 1 )
	{
		a = vertices[0].pointA;
		b = vertices[0].pointB;
		return;
	}

	a = b = {};

	for ( int i = 0; i < count; ++i )
	{
		a += vertices[i].pointA * weights[i];
		b += vertices[i].pointB * weights[i];
	}

	if ( count == 4 )
		b = a;
}

float RnGJKSimplex::GetMetric() const
{
	if ( count < 2 )
		return 0;

	RnVector3 a = vertices[0].difference;
	RnVector3 ab = vertices[1].difference - a;

	if ( count == 2 )
		return ab.Length();

	RnVector3 ac = vertices[2].difference - a;

	if ( count == 3 )
		return 0.5f * ab.Cross( ac ).Length();

	return ab.Dot( ac.Cross( vertices[3].difference - a ) ) / 6.0f;
}

void RnGJKSimplex::ReadCache( const RnTransform& a, const RnGJKProxy& pa, const RnTransform& b, const RnGJKProxy& pb,
                              const RnGJKSimplexCache& cache )
{
	count = previous.count = 0;
	auto restore = [&]( int i, int j )
	{
		weights[count] = 0;
		AddVertex( i, a.position + a.orientation.Rotate( pa.vertices[i] ),
		           j, b.position + b.orientation.Rotate( pb.vertices[j] ) );
	};

	for ( int i = 0; i < cache.count && cache.count <= 4; ++i )
	{
		if ( cache.indexA[i] >= pa.count || cache.indexB[i] >= pb.count )
		{
			count = 0;
			break;
		}

		restore( cache.indexA[i], cache.indexB[i] );
	}

	float metric = GetMetric();

	if ( !count || metric > 2 * cache.metric || metric < 0.5f * cache.metric || metric < FLT_EPSILON )
	{
		count = 0;
		restore( 0, 0 );
	}
}

void RnGJKSimplex::WriteCache( RnGJKSimplexCache& cache ) const
{
	cache.metric = GetMetric();
	cache.count = count;

	for ( int i = 0; i < count; ++i )
	{
		cache.indexA[i] = vertices[i].indexA;
		cache.indexB[i] = vertices[i].indexB;
		cache.weights[i] = weights[i];
	}
}

bool RnGJKSimplex::CheckCache( int i, int j ) const
{
	for ( int k = 0; k < previous.count; ++k )
		if ( previous.indexA[k] == i && previous.indexB[k] == j )
			return true;

	return false;
}

bool RnGJKSimplex::Solve()
{
	// Save even the pairs that the region tests are about to discard.
	previous.count = count;

	for ( int i = 0; i < count; ++i )
	{
		previous.indexA[i] = vertices[i].indexA;
		previous.indexB[i] = vertices[i].indexB;
	}

	switch ( count )
	{
		case 1: return Solve1();
		case 2: return Solve2();
		case 3: return Solve3();
		case 4: return Solve4();
		default: return false;
	}
}

bool RnGJKSimplex::Solve1()
{
	weights[0] = 1;
	return true;
}

bool RnGJKSimplex::Solve2()
{
	return Reduce( 2 );
}
bool RnGJKSimplex::Solve3()
{
	return Reduce( 3 );
}
bool RnGJKSimplex::Solve4()
{
	return Reduce( 4 );
}

// Test the origin against vertex, edge and face Voronoi regions in turn.
// The order of each surviving subset is observable in WriteCache.
bool RnGJKSimplex::Reduce( int n )
{
	RnVector3 p[4];

	for ( int i = 0; i < n; ++i )
		p[i] = vertices[i].difference;

	for ( int i = 0; i < n; ++i )
	{
		bool closest = true;

		for ( int j = 0; j < n; ++j )
			if ( p[i].Dot( p[j] - p[i] ) < 0 )
				closest = false;

		if ( closest )
		{
			vertices[0] = vertices[i];
			count = 1;
			return Solve1();
		}
	}

	const int triangleEdges[][2] = { {0,1}, {1,2}, {2,0} };
	const int tetrahedronEdges[][2] = { {0,1}, {0,2}, {0,3}, {1,2}, {2,3}, {3,1} };
	const int (*edges)[2] = n == 4 ? tetrahedronEdges : triangleEdges;

	for ( int e = 0; e < n * (n - 1) / 2; ++e )
	{
		auto [i,j] = edges[e];
		RnVector3 d = p[j] - p[i];
		float u = p[j].Dot( d ), v = -p[i].Dot( d );
		if ( u <= 0 || v <= 0 )
			continue;

		RnVector3 area = p[i].Cross( p[j] );
		bool outside = true;

		for ( int k = 0; k < n; ++k )
			if ( k != i && k != j && area.Dot( d.Cross( p[k] - p[i] ) ) > 0 )
				outside = false;

		if ( !outside )
			continue;

		float denominator = d.LengthSquared();
		if ( denominator <= 0 )
			return false;

		Vertex second = vertices[j];
		vertices[0] = vertices[i];
		vertices[1] = second;
		weights[0] = u / denominator;
		weights[1] = v / denominator;
		count = 2;
		return true;
	}

	if ( n == 2 )
		return false;

	const int faces[][4] = { {0,2,1,3}, {0,1,3,2}, {0,3,2,1}, {1,2,3,0}, {0,1,2,3} };
	float volume = n == 4 ? (p[1] - p[0]).Dot( (p[2] - p[0]).Cross( p[3] - p[0] ) ) : 0;

	for ( int f = n == 3 ? 4 : 0; f < (n == 3 ? 5 : 4); ++f )
	{
		auto [i,j,k,opposite] = faces[f];
		RnVector3 normal = (p[j] - p[i]).Cross( p[k] - p[i] );
		float u = normal.Dot( p[j].Cross( p[k] ) );
		float v = normal.Dot( p[k].Cross( p[i] ) );
		float w = normal.Dot( p[i].Cross( p[j] ) );

		if ( n == 4 )
		{
			float part = p[i].Dot( p[j].Cross( p[k] ) );

			if ( volume != 0 )
				weights[opposite] = part / volume;

			if ( part * std::copysign( 1.0f, volume ) >= 0 || u <= 0 || v <= 0 || w <= 0 )
				continue;
		}

		float denominator = normal.LengthSquared();
		if ( denominator <= 0 )
			return false;

		Vertex second = vertices[j], third = vertices[k];
		vertices[0] = vertices[i];
		vertices[1] = second;
		vertices[2] = third;
		weights[0] = u / denominator;
		weights[1] = v / denominator;
		weights[2] = w / denominator;
		count = 3;
		return true;
	}

	return volume != 0;
}

int rnUniqueCount( int count, const unsigned char* indices )
{
	if ( count < 1 || count > 3 )
		return 0;

	int unique = 1;

	if ( count >= 2 && indices[1] != indices[0] )
		++unique;

	if ( count == 3 && indices[2] != indices[0] && indices[2] != indices[1] )
		++unique;

	return unique;
}

bool rnCheckFastEdges( const RnTransform& a, const RnVector3& edgeA, const RnTransform& b, const RnVector3& edgeB, const RnVector3& direction )
{
	RnVector3 normal = a.orientation.Rotate( edgeA ).Cross( b.orientation.Rotate( edgeB ) );
	float squared = normal.LengthSquared();
	if ( squared <= RnGeometryMath::ZeroThreshold )
		return false;

	float length = std::sqrt( squared );
	return (normal / length).Dot( direction ) < 0;
}
