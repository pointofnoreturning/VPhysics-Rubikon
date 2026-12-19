//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#pragma once

#include <cstddef>

struct qhVector3
{
	float X, Y, Z;
};

struct qhPlane
{
	float Distance( const qhVector3 &p ) const
	{
		return ( Normal.X * p.X + Normal.Y * p.Y ) + ( Normal.Z * p.Z - Offset );
	}

	qhVector3 Normal;
	float Offset;
};

class qhFace;
class qhHalfEdge;

struct qhVertex
{
	qhVertex *Prev, *Next;
	int Mark;
	qhVector3 Position;
	qhFace *ConflictFace;
	int Index;
};

class qhHalfEdge
{
public:
	bool IsConvex( float tolerance ) const;
	bool IsConcave( float tolerance ) const;

	qhHalfEdge *Prev, *Next;
	qhVertex *Origin;
	qhFace *Face;
	qhHalfEdge *Twin;
};

class qhFace
{
public:
	bool IsTriangle() const;

	qhFace *Prev, *Next;
	qhHalfEdge *Edge;
	int Mark;
	float Area;
	qhVector3 Centroid;
	qhPlane Plane;
	bool Flipped;
	qhVertex ConflictHead;
	unsigned char reserved70[8]; // CreateFace explicitly clears this word.
};

void qhLinkFace( qhFace *face, int index, qhHalfEdge *twin );
void qhLinkFaces( qhFace *a, int i, qhFace *b, int j );
void qhNewellPlane( qhFace *face );
int qhVertexCount( const qhFace *face );
bool qhCheckConsistency( const qhFace *face );
bool qhIsConvex( const qhFace *face, float tolerance );
