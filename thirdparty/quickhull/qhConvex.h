//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#pragma once

#include "qhHalfEdge.h"
#include <new>
#include <type_traits>

void *qhDefaultAlloc( std::size_t bytes, std::size_t alignment );
void qhDefaultFree( void *ptr );
extern decltype( &qhDefaultAlloc ) qhAllocHook;
extern decltype( &qhDefaultFree ) qhFreeHook;
void *qhAlloc( std::size_t bytes, std::size_t alignment );
void qhFree( void *ptr );

struct qhBounds3
{
	qhVector3 Min, Max;
};

struct qhMatrix3
{
	qhVector3 C1, C2, C3;
};

struct qhMass
{
	float Weight;
	qhVector3 Center;
	qhMatrix3 Inertia;
};

template <class T>
class qhArray
{
	static_assert( std::is_trivially_copyable_v<T> );

public:
	qhArray() = default;
	~qhArray()
	{
		qhFree( first );
	}
	qhArray( const qhArray & ) = delete;
	qhArray &operator=( const qhArray & ) = delete;

	int Size() const
	{
		return first ? int( last - first ) : 0;
	}
	T *begin()
	{
		return first;
	}
	T *end()
	{
		return last;
	}
	T &operator[]( int i )
	{
		return first[i];
	}
	const T *begin() const
	{
		return first;
	}
	const T *end() const
	{
		return last;
	}
	const T &operator[]( int i ) const
	{
		return first[i];
	}

	void Reserve( int count )
	{
		if ( count <= 0 || ( first && count <= limit - first ) )
			return;

		T *data = static_cast<T *>( qhAlloc( sizeof( T ) * count, alignof( T ) ) );

		if ( !data )
			throw std::bad_alloc();

		int size = Size();

		for ( int i = 0; i < size; ++i )
			new ( data + i ) T( first[i] );

		qhFree( first );
		first = data;
		last = data + size;
		limit = data + count;
	}

	void PushBack( const T &value )
	{
		// The argument can refer to an element of this array.
		T copy = value;

		if ( last == limit )
			Reserve( Size() + Size() / 2 + 1 );

		new ( last++ ) T( copy );
	}

private:
	T *first = nullptr, *last = nullptr, *limit = nullptr;
};

template <class T>
struct qhPool
{
	void Allocate( int count );
	T *Take();
	void Release( T *item );

	int Capacity = 0;
	T *Data = nullptr;
	int Free = -1;
};

class qhConvex
{
public:
	qhConvex();
	~qhConvex();
	qhConvex( const qhConvex & ) = delete;
	qhConvex &operator=( const qhConvex & ) = delete;

	bool IsConsistent() const;
	qhBounds3 ComputeBounds() const;
	qhMass ComputeMass( float density ) const;
	void Construct( const qhArray<qhVector3> &points, int maxVertices = 0 );
	void Construct( int count, const float *xyz, int maxVertices = 0 );
	void Construct( int count, const double *xyz, int maxVertices = 0 );

private:
	void AllocateMemory( int count );
	qhVertex *CreateVertex( const qhVector3 &point, int index );
	void DestroyVertex( qhVertex *vertex );
	qhFace *CreateFace( qhVertex *a, qhVertex *b, qhVertex *c );
	void DestroyFace( qhFace *face );
	void ComputeTolerance( int count, const qhVector3 *points );
	bool BuildInitialHull( int count, const qhVector3 *points );
	qhVertex *NextConflictVertex();
	void CleanHull( const qhVector3 &translation );
	void BuildHorizon( qhArray<qhHalfEdge*> &horizon, qhVertex *apex, qhFace *seed, qhHalfEdge *entry );
	void ResolveVertices( const qhArray<qhFace*> &cone );
	void ResolveFaces( const qhArray<qhFace*> &cone );
	void DestroyEdges( qhHalfEdge *first, qhHalfEdge *end );
	void AbsorbFaces( qhFace *face, qhArray<qhFace*> &merged );
	void BuildCone( qhArray<qhFace*> &cone, const qhArray<qhHalfEdge*> &horizon, qhVertex *apex );
	void ConnectEdges( qhHalfEdge *prev, qhHalfEdge *next, qhArray<qhFace*> &merged );
	void ConnectFaces( qhHalfEdge *edge );
	bool MergeConcave( qhFace *face );
	bool MergeCoplanar( qhFace *face );
	void MergeFaces( const qhArray<qhFace*> &cone );
	void AddVertexToHull( qhVertex *vertex );

public:
	float Tolerance = 0, MinRadius = 0, MinOutside = 0;
	qhVector3 InteriorPoint{};
	qhVertex Orphans{}, Vertices{};
	qhFace Faces{};
	qhPool<qhVertex> VertexPool;
	qhPool<qhHalfEdge> EdgePool;
	qhPool<qhFace> FacePool;
};
