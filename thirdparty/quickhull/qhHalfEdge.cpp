//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#include "qhHalfEdge.h"
#include "rubikon/rnmath.h"

#include <cmath>

bool qhHalfEdge::IsConvex( float tolerance ) const
{
	return Face->Plane.Distance( Twin->Face->Centroid ) < -tolerance;
}

bool qhHalfEdge::IsConcave( float tolerance ) const
{
	return Face->Plane.Distance( Twin->Face->Centroid ) > tolerance;
}

bool qhFace::IsTriangle() const
{
	return qhVertexCount( this ) == 3;
}

static qhHalfEdge *EdgeAt( qhFace *face, int index )
{
	qhHalfEdge *edge = face->Edge;

	for ( int i = 0; i < index; ++i )
		edge = edge->Next;

	return edge;
}

void qhLinkFace( qhFace *face, int index, qhHalfEdge *twin )
{
	qhHalfEdge *edge = EdgeAt( face, index );
	edge->Twin = twin;
	twin->Twin = edge;
}

void qhLinkFaces( qhFace *a, int i, qhFace *b, int j )
{
	qhLinkFace( a, i, EdgeAt( b, j ) );
}

static float LengthSquared( const qhVector3 &v )
{
	return v.X * v.X + v.Y * v.Y + v.Z * v.Z;
}

static qhVector3 Scale( const qhVector3 &v, float s )
{
	return { v.X * s, v.Y * s, v.Z * s };
}

void qhNewellPlane( qhFace *face )
{
	const qhHalfEdge *edge = face->Edge;
	qhVector3 shift = Scale( edge->Origin->Position, 2.0f );
	qhVector3 sum{}, n{};
	int count = 0;
	do
	{
		const qhVector3& a = edge->Origin->Position;
		const qhVector3& b = edge->Twin->Origin->Position;
		sum.X += a.X;
		sum.Y += a.Y;
		sum.Z += a.Z;
		// Translate both endpoints by the first vertex before summing.
		n.X += ( a.Y - b.Y ) * ( a.Z - shift.Z + b.Z );
		n.Y += ( a.Z - b.Z ) * ( a.X - shift.X + b.X );
		n.Z += ( a.X - b.X ) * ( a.Y - shift.Y + b.Y );
		++count;
		edge = edge->Next;
	} while ( edge != face->Edge );

	float length = std::sqrt( LengthSquared( n ) );
	face->Area = 0.5f * length;
	qhVector3 c = Scale( sum, 1.0f / count );
	face->Centroid = c;
	n = Scale( n, 1.0f / length );
	face->Plane = { n, c.X * n.X + c.Y * n.Y + c.Z * n.Z };
}

int qhVertexCount( const qhFace *face )
{
	int count = 0;
	const qhHalfEdge *edge = face->Edge;
	do
	{
		++count;
		edge = edge->Next;
	} while ( edge != face->Edge );
	return count;
}

bool qhCheckConsistency( const qhFace *face )
{
	constexpr int deleted = 1;

	if ( face->Mark == deleted || qhVertexCount( face ) < 3 )
		return false;

	const qhHalfEdge *edge = face->Edge;
	do
	{
		const qhHalfEdge *twin = edge->Twin;

		if ( !twin || !twin->Face || twin->Face == face || twin->Face->Mark == deleted )
			return false;

		if ( twin->Twin != edge || edge->Next->Origin != twin->Origin ||
		     edge->Origin != twin->Next->Origin || edge->Face != face )
			return false;
		edge = edge->Next;
	} while ( edge != face->Edge );
	return true;
}

bool qhIsConvex( const qhFace *face, float tolerance )
{
	const qhVector3& normal = face->Plane.Normal;
	const qhHalfEdge *edge = face->Edge;
	do
	{
		const qhVector3& a = edge->Origin->Position;
		const qhVector3& b = edge->Twin->Origin->Position;
		qhVector3 d{ b.X - a.X, b.Y - a.Y, b.Z - a.Z };
		qhVector3 n{ d.Y * normal.Z - d.Z * normal.Y,
		                   d.Z * normal.X - d.X * normal.Z,
		                   d.X * normal.Y - d.Y * normal.X };
		float length2 = LengthSquared( n );
		qhPlane side{};

		if ( length2 > RnGeometryMath::ZeroThreshold )
		{
			float s = 1.0f / std::sqrt( length2 );
			side.Normal = Scale( n, s );
			side.Offset = ( n.Y * b.Y + n.Z * b.Z + n.X * b.X ) * s;
		}

		edge = edge->Next;

		if ( side.Distance( edge->Twin->Origin->Position ) > -tolerance )
			return false;
	} while ( edge != face->Edge );
	return true;
}
