//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#include "qhConvex.h"
#include "rubikon/rnmath.h"

#include <algorithm>
#include <climits>
#include <cmath>
#include <cstdlib>
#include <numbers>
#include <cstring>

#ifdef _WIN32
#include <malloc.h>
#endif

constexpr int Deleted = 1;

static qhVector3 operator+( qhVector3 a, qhVector3 b )
{
	return { a.X + b.X, a.Y + b.Y, a.Z + b.Z };
}

static qhVector3 operator-( qhVector3 a, qhVector3 b )
{
	return { a.X - b.X, a.Y - b.Y, a.Z - b.Z };
}

static qhVector3 operator*( qhVector3 a, float s )
{
	return { a.X * s, a.Y * s, a.Z * s };
}

static float Dot( qhVector3 a, qhVector3 b )
{
	return a.X * b.X + a.Y * b.Y + a.Z * b.Z;
}

static qhVector3 Cross( qhVector3 a, qhVector3 b )
{
	return { a.Y * b.Z - a.Z * b.Y, a.Z * b.X - a.X * b.Z, a.X * b.Y - a.Y * b.X };
}

template <class T>
static void InitList( T &head )
{
	head.Prev = head.Next = &head;
}

template <class T>
static void InsertBeforeTail( T &head, T *item )
{
	// Insert before head.Prev, keeping the first item at the tail.
	T *tail = head.Prev;
	item->Prev = tail->Prev;
	item->Next = tail;
	tail->Prev->Next = item;
	tail->Prev = item;
}

template <class T>
static void Remove( T *item )
{
	item->Prev->Next = item->Next;
	item->Next->Prev = item->Prev;
	item->Prev = item->Next = nullptr;
}

static void AssignConflict( qhVertex *vertex, qhFace *face )
{
	vertex->ConflictFace = face;
	InsertBeforeTail( face->ConflictHead, vertex );
}

template <class Range>
static qhFace *OutsideFace( const Range &faces, qhVector3 point, float threshold )
{
	qhFace *best = nullptr;

	for ( qhFace* face : faces )
	{
		float distance = face->Plane.Distance( point );

		if ( !face->Mark && distance > threshold )
		{
			threshold = distance;
			best = face;
		}
	}

	return best;
}

// Free slots store the next index in the first four bytes of Prev.
template <class T>
void qhPool<T>::Allocate( int count )
{
	Data = static_cast<T *>( qhAlloc( sizeof( T ) * count, alignof( T ) ) );

	if ( !Data )
		throw std::bad_alloc();

	Capacity = count;
	Free = -1;

	for ( int i = count - 1; i >= 0; --i )
		Release( new ( Data + i ) T );
}

template <class T>
T *qhPool<T>::Take()
{
	if ( Free < 0 )
		throw std::bad_alloc();

	T *item = Data + Free;
	std::memcpy( &Free, item, sizeof( Free ) );
	*item = {};
	return item;
}

template <class T>
void qhPool<T>::Release( T *item )
{
	std::memcpy( &item->Prev, &Free, sizeof( Free ) );
	Free = int( item - Data );
}

qhConvex::qhConvex()
{
	InitList( Orphans );
	InitList( Vertices );
	InitList( Faces );
	InitList( Faces.ConflictHead );
}

qhConvex::~qhConvex()
{
	while ( Faces.Next != &Faces )
	{
		qhFace* face = Faces.Next;
		Remove( face );
		DestroyFace( face );
	}
	while ( Vertices.Next != &Vertices )
	{
		qhVertex* vertex = Vertices.Next;
		Remove( vertex );
		DestroyVertex( vertex );
	}

	qhFree( FacePool.Data );
	qhFree( EdgePool.Data );
	qhFree( VertexPool.Data );
}

bool qhConvex::IsConsistent() const
{
	int vertices = 0, edges = 0, faces = 0;

	for ( qhVertex* v = Vertices.Next; v != &Vertices; v = v->Next )
		++vertices;

	for ( qhFace* f = Faces.Next; f != &Faces; f = f->Next )
	{
		++faces;

		if ( !f->Edge || f->Mark || !qhCheckConsistency( f ) || !( f->Plane.Distance( InteriorPoint ) <= 0 ) )
			return false;

		qhHalfEdge* e = f->Edge;
		do
		{
			qhVector3 d = e->Origin->Position - e->Twin->Origin->Position;

			if ( e->Prev->Next != e || e->Next->Prev != e || Dot( d, d ) < RnGeometryMath::ZeroThreshold )
				return false;

			++edges;
			e = e->Next;
		} while ( e != f->Edge );
	}

	return vertices - edges / 2 + faces == 2;
}

qhBounds3 qhConvex::ComputeBounds() const
{
	qhBounds3 bounds{ { FLT_MAX, FLT_MAX, FLT_MAX }, { -FLT_MAX, -FLT_MAX, -FLT_MAX } };

	for ( qhVertex* v = Vertices.Next; v != &Vertices; v = v->Next )
	{
		qhVector3 p = v->Position;
		qhVector3& lo = bounds.Min;
		qhVector3& hi = bounds.Max;
		lo = { std::min( lo.X, p.X ), std::min( lo.Y, p.Y ), std::min( lo.Z, p.Z ) };
		hi = { std::max( hi.X, p.X ), std::max( hi.Y, p.Y ), std::max( hi.Z, p.Z ) };
	}

	return bounds;
}

qhMass qhConvex::ComputeMass( float density ) const
{
	// Integrate signed tetrahedra from the origin to each face triangle.
	float volume6 = 0, xx = 0, yy = 0, zz = 0, xy = 0, xz = 0, yz = 0;
	qhVector3 moment{};

	for ( qhFace* f = Faces.Next; f != &Faces; f = f->Next )
	{
		qhVector3 a = f->Edge->Origin->Position;

		for ( qhHalfEdge* e = f->Edge->Next; e->Next != f->Edge; e = e->Next )
		{
			qhVector3 b = e->Origin->Position;
			qhVector3 c = e->Next->Origin->Position;
			qhVector3 s = a + b + c;
			float det = Dot( a, Cross( b, c ) );
			volume6 += det;
			moment = moment + s * det;
			auto product = [&]( float qhVector3::*i, float qhVector3::*j ) {
				return det * ( ( a.*i * a.*j + b.*i * b.*j ) + ( c.*i * c.*j + s.*i * s.*j ) );
			};
			constexpr float qhVector3::*x = &qhVector3::X;
			constexpr float qhVector3::*y = &qhVector3::Y;
			constexpr float qhVector3::*z = &qhVector3::Z;
			xx += product( x, x );
			yy += product( y, y );
			zz += product( z, z );
			xy += product( x, y );
			xz += product( x, z );
			yz += product( y, z );
		}
	}

	float mass = ( density * ( 1.0f / 6 ) ) * volume6;
	float scale = density * ( 1.0f / 120 );
	qhVector3 center = moment * ( 1.0f / ( 4 * volume6 ) );
	auto [x, y, z] = center;
	// Shift the inertia tensor to the center of mass.
	xy = -( scale * xy - mass * x * y );
	xz = -( scale * xz - mass * x * z );
	yz = -( scale * yz - mass * ( y * z ) );
	return { mass, center, {
		{ scale * ( yy + zz ) - mass * ( y * y + z * z ), xy, xz },
		{ xy, scale * ( xx + zz ) - mass * ( x * x + z * z ), yz },
		{ xz, yz, scale * ( xx + yy ) - mass * ( x * x + y * y ) }
	} };
}

void qhConvex::AllocateMemory( int count )
{
	if ( count > INT_MAX / 12 )
		throw std::bad_alloc();

	VertexPool.Allocate( 2 * count );
	EdgePool.Allocate( 12 * ( count - 2 ) );
	FacePool.Allocate( 4 * ( count - 2 ) );
}

qhVertex *qhConvex::CreateVertex( const qhVector3 &point, int index )
{
	qhVertex* v = VertexPool.Take();
	v->Position = point;
	v->Index = index;
	v->Mark = 2;
	return v;
}

void qhConvex::DestroyVertex( qhVertex *vertex )
{
	VertexPool.Release( vertex );
}

qhFace *qhConvex::CreateFace( qhVertex *a, qhVertex *b, qhVertex *c )
{
	qhFace* face = FacePool.Take();
	InitList( face->ConflictHead );
	qhHalfEdge* x = EdgePool.Take();
	qhHalfEdge* y = EdgePool.Take();
	qhHalfEdge* z = EdgePool.Take();
	*x = { z, y, a, face, nullptr };
	*y = { x, z, b, face, nullptr };
	*z = { y, x, c, face, nullptr };
	face->Edge = x;
	qhVector3 p = a->Position;
	qhVector3 n = Cross( b->Position - p, c->Position - p );
	float length2 = Dot( n, n );
	float length = std::sqrt( length2 );
	face->Area = 0.5f * length;
	face->Centroid = ( p + b->Position + c->Position ) * ( 1.0f / 3 );

	if ( length2 > RnGeometryMath::ZeroThreshold )
	{
		face->Plane.Normal = { n.X / length, n.Y / length, n.Z / length };
		face->Plane.Offset = ( ( n.Y * p.Y + n.Z * p.Z ) + n.X * p.X ) / length;
	}

	face->Flipped = face->Plane.Distance( InteriorPoint ) > 0;
	return face;
}

void qhConvex::DestroyFace( qhFace *face )
{
	if ( qhHalfEdge* edge = face->Edge )
	{
		do
		{
			qhHalfEdge* next = edge->Next;
			EdgePool.Release( edge );
			edge = next;
		} while ( edge != face->Edge );
	}

	FacePool.Release( face );
}

void qhConvex::ComputeTolerance( int count, const qhVector3 *points )
{
	qhVector3 extent{};

	for ( int i = 0; i < count; ++i )
	{
		extent.X = std::max( extent.X, std::abs( points[i].X ) );
		extent.Y = std::max( extent.Y, std::abs( points[i].Y ) );
		extent.Z = std::max( extent.Z, std::abs( points[i].Z ) );
	}

	float radius = std::max( { extent.X, extent.Y, extent.Z } );
	float sum = std::min( std::numbers::sqrt3_v<float> * radius, extent.X + extent.Y + extent.Z );
	Tolerance = FLT_EPSILON * ( 3.03f * sum + radius );
	MinRadius = 4 * Tolerance;
	MinOutside = 2 * MinRadius;
}

bool qhConvex::BuildInitialHull( int count, const qhVector3 *p )
{
	// Use the widest coordinate range, preferring X then Y on ties.
	int a = 0, b = 0, c = -1, d = -1;
	float threshold = 2 * Tolerance;
	float best = threshold;

	for ( float qhVector3::* axis : { &qhVector3::X, &qhVector3::Y, &qhVector3::Z } )
	{
		int lo = 0, hi = 0;

		for ( int i = 1; i < count; ++i )
		{
			if ( p[i].*axis < p[lo].*axis )
				lo = i;

			if ( p[i].*axis > p[hi].*axis )
				hi = i;
		}

		float width = p[hi].*axis - p[lo].*axis;

		if ( width > best )
		{
			a = lo;
			b = hi;
			best = width;
		}
	}

	if ( a == b )
		return false;

	qhVector3 line = p[b] - p[a];
	float inverse = 1.0f / Dot( line, line );
	best = threshold;

	for ( int i = 0; i < count; ++i )
	{
		if ( i == a || i == b )
			continue;

		qhVector3 delta = p[i] - p[a];
		qhVector3 residual = delta - line * ( Dot( line, delta ) * inverse );
		float distance = std::sqrt( Dot( residual, residual ) );

		if ( distance > best )
		{
			best = distance;
			c = i;
		}
	}

	if ( c < 0 )
		return false;

	qhVector3 n = Cross( line, p[c] - p[a] );
	float length2 = Dot( n, n );
	if ( length2 <= RnGeometryMath::ZeroThreshold )
		return false;

	float scale = 1.0f / std::sqrt( length2 );
	float offset = ( n.Y * p[a].Y + n.Z * p[a].Z + n.X * p[a].X ) * scale;
	qhPlane plane{ n * scale, offset };
	best = threshold;

	for ( int i = 0; i < count; ++i )
	{
		if ( i == a || i == b || i == c )
			continue;

		float distance = std::abs( plane.Distance( p[i] ) );

		if ( distance > best )
		{
			best = distance;
			d = i;
		}
	}

	if ( d < 0 )
		return false;

	if ( Dot( p[a] - p[d], Cross( p[b] - p[d], p[c] - p[d] ) ) < 0 )
		std::swap( b, c );

	InteriorPoint = ( p[a] + p[b] + p[c] + p[d] ) * 0.25f;

	auto add = [&]( int index ) {
		qhVertex* v = CreateVertex( p[index], index );
		InsertBeforeTail( Vertices, v );
		return v;
	};
	qhVertex* v0 = add( a );
	qhVertex* v1 = add( b );
	qhVertex* v2 = add( c );
	qhVertex* v3 = add( d );
	qhFace *seed[] = { CreateFace( v0, v1, v2 ), CreateFace( v3, v1, v0 ),
	                   CreateFace( v3, v2, v1 ), CreateFace( v3, v0, v2 ) };

	for ( qhFace* f : seed )
		InsertBeforeTail( Faces, f );

	for ( int i = 0; i < 3; ++i )
	{
		qhLinkFaces( seed[0], i, seed[i + 1], 1 );
		qhLinkFaces( seed[i + 1], 0, seed[( i + 1 ) % 3 + 1], 2 );
	}

	qhFace *ordered[] = { seed[1], seed[2], seed[3], seed[0] };

	for ( int i = 0; i < count; ++i )
	{
		if ( i == a || i == b || i == c || i == d )
			continue;

		if ( qhFace* face = OutsideFace( ordered, p[i], MinOutside ) )
			AssignConflict( CreateVertex( p[i], i ), face );
	}

	return true;
}

qhVertex *qhConvex::NextConflictVertex()
{
	qhVertex *result = nullptr;
	float best = MinRadius;

	for ( qhFace* f = Faces.Next; f != &Faces; f = f->Next )
	{
		for ( qhVertex* v = f->ConflictHead.Next; v != &f->ConflictHead; v = v->Next )
		{
			float distance = f->Plane.Distance( v->Position );

			if ( distance > best )
			{
				result = v;
				best = distance;
			}
		}
	}

	return result;
}

void qhConvex::CleanHull( const qhVector3 &translation )
{
	for ( qhFace* f = Faces.Next; f != &Faces; f = f->Next )
	{
		while ( f->ConflictHead.Next != &f->ConflictHead )
		{
			qhVertex* v = f->ConflictHead.Next;
			Remove( v );
			DestroyVertex( v );
		}

		qhHalfEdge* edge = f->Edge;
		do
		{
			edge->Origin->Mark = 0;
			edge = edge->Next;
		} while ( edge != f->Edge );

		qhVector3 n = f->Plane.Normal;
		f->Plane.Offset = ( n.X * translation.X + n.Y * translation.Y )
		               + ( n.Z * translation.Z + f->Plane.Offset );
		f->Centroid = f->Centroid + translation;
	}

	for ( qhVertex* v = Vertices.Next; v != &Vertices; )
	{
		qhVertex* next = v->Next;

		if ( v->Mark )
		{
			Remove( v );
			DestroyVertex( v );
		}
		else
		{
			v->Position = v->Position + translation;
		}

		v = next;
	}

	InteriorPoint = InteriorPoint + translation;
}

void qhConvex::BuildHorizon( qhArray<qhHalfEdge*> &horizon, qhVertex *apex, qhFace *seed, qhHalfEdge *entry )
{
	seed->Mark = Deleted;

	while ( seed->ConflictHead.Next != &seed->ConflictHead )
	{
		qhVertex* v = seed->ConflictHead.Next;
		Remove( v );
		v->ConflictFace = nullptr;
		InsertBeforeTail( Orphans, v );
	}

	qhHalfEdge* edge = entry ? entry->Next : seed->Edge;
	qhHalfEdge* stop = entry ? entry : seed->Edge;
	do
	{
		qhFace* other = edge->Twin->Face;

		if ( !other->Mark )
		{
			if ( other->Plane.Distance( apex->Position ) > MinRadius )
				BuildHorizon( horizon, apex, other, edge->Twin );
			else
				horizon.PushBack( edge );
		}

		edge = edge->Next;
	} while ( edge != stop );
}

void qhConvex::ResolveVertices( const qhArray<qhFace*> &cone )
{
	while ( Orphans.Next != &Orphans )
	{
		qhVertex* v = Orphans.Next;
		Remove( v );

		if ( qhFace* face = OutsideFace( cone, v->Position, MinOutside ) )
			AssignConflict( v, face );
		else
			DestroyVertex( v );
	}
}

void qhConvex::ResolveFaces( const qhArray<qhFace*> &cone )
{
	for ( qhFace* face = Faces.Next; face != &Faces; )
	{
		qhFace* next = face->Next;

		if ( face->Mark == Deleted )
		{
			Remove( face );
			DestroyFace( face );
		}

		face = next;
	}

	for ( qhFace* face : cone )
	{
		if ( face->Mark == Deleted )
			DestroyFace( face );
		else
			InsertBeforeTail( Faces, face );
	}
}

void qhConvex::DestroyEdges( qhHalfEdge *first, qhHalfEdge *end )
{
	while ( first != end )
	{
		qhHalfEdge* next = first->Next;
		EdgePool.Release( first );
		first = next;
	}
}

void qhConvex::AbsorbFaces( qhFace *face, qhArray<qhFace*> &merged )
{
	for ( qhFace* old : merged )
	{
		while ( old->ConflictHead.Next != &old->ConflictHead )
		{
			qhVertex* v = old->ConflictHead.Next;
			Remove( v );

			if ( face->Plane.Distance( v->Position ) > MinOutside )
			{
				AssignConflict( v, face );
			}
			else
			{
				v->ConflictFace = nullptr;
				InsertBeforeTail( Orphans, v );
			}
		}
	}
}

void qhConvex::BuildCone( qhArray<qhFace*> &cone, const qhArray<qhHalfEdge*> &horizon, qhVertex *apex )
{
	for ( qhHalfEdge* edge : horizon )
	{
		qhFace* face = CreateFace( apex, edge->Origin, edge->Twin->Origin );
		cone.PushBack( face );
		qhLinkFace( face, 1, edge->Twin );
	}

	for ( int i = 0; i < cone.Size(); ++i )
		qhLinkFaces( cone[i ? i - 1 : cone.Size() - 1], 2, cone[i], 0 );
}

void qhConvex::ConnectEdges( qhHalfEdge *prev, qhHalfEdge *next, qhArray<qhFace*> &merged )
{
	qhFace* opposite = prev->Twin->Face;

	if ( opposite != next->Twin->Face )
	{
		prev->Next = next;
		next->Prev = prev;
		return;
	}

	// Both segments border the same face. Collapse the redundant vertex.
	if ( next->Face->Edge == next )
		next->Face->Edge = prev;

	qhHalfEdge* twin = next->Twin;

	if ( opposite->IsTriangle() )
	{
		twin = twin->Prev->Twin;
		opposite->Mark = Deleted;
		merged.PushBack( opposite );
	}
	else
	{
		if ( opposite->Edge == prev->Twin )
			opposite->Edge = twin;

		twin->Next = prev->Twin->Next;
		twin->Next->Prev = twin;
		EdgePool.Release( prev->Twin );
	}

	prev->Next = next->Next;
	prev->Next->Prev = prev;
	prev->Twin = twin;
	twin->Twin = prev;
	Remove( next->Origin );
	DestroyVertex( next->Origin );
	EdgePool.Release( next );
	qhNewellPlane( twin->Face );
}

void qhConvex::ConnectFaces( qhHalfEdge *edge )
{
	qhFace* face = edge->Face;
	qhFace* other = edge->Twin->Face;
	qhHalfEdge* before = edge->Prev;
	qhHalfEdge* after = edge->Next;
	qhHalfEdge* first = edge->Twin->Next;
	qhHalfEdge* last = edge->Twin->Prev;
	// Find the entire shared chain before splicing the two boundaries.
	while ( before->Twin->Face == other )
	{
		before = before->Prev;
		first = first->Next;
	}
	while ( after->Twin->Face == other )
	{
		after = after->Next;
		last = last->Prev;
	}

	face->Edge = before;
	qhArray<qhFace*> merged;
	merged.PushBack( other );
	other->Mark = Deleted;
	other->Edge = nullptr;

	for ( qhHalfEdge* e = first; e != last->Next; e = e->Next )
		e->Face = face;

	DestroyEdges( before->Next, after );
	DestroyEdges( last->Next, first );
	ConnectEdges( before, first, merged );
	ConnectEdges( last, after, merged );
	qhNewellPlane( face );
	AbsorbFaces( face, merged );
}

bool qhConvex::MergeConcave( qhFace *face )
{
	qhHalfEdge* e = face->Edge;
	do
	{
		if ( e->IsConcave( MinRadius ) || e->Twin->IsConcave( MinRadius ) )
		{
			ConnectFaces( e );
			return true;
		}

		e = e->Next;
	} while ( e != face->Edge );
	return false;
}

bool qhConvex::MergeCoplanar( qhFace *face )
{
	qhHalfEdge* e = face->Edge;
	do
	{
		if ( !e->IsConvex( MinRadius ) || !e->Twin->IsConvex( MinRadius ) )
		{
			ConnectFaces( e );
			return true;
		}

		e = e->Next;
	} while ( e != face->Edge );
	return false;
}

void qhConvex::MergeFaces( const qhArray<qhFace*> &cone )
{
	for ( qhFace* face : cone )
	{
		if ( face->Mark || !face->Flipped )
			continue;

		face->Flipped = false;
		qhHalfEdge* largest = face->Edge;

		for ( qhHalfEdge* e = largest->Next; e != face->Edge; e = e->Next )
			if ( e->Twin->Face->Area > largest->Twin->Face->Area )
				largest = e;

		ConnectFaces( largest );
	}

	for ( qhFace* face : cone )
		if ( !face->Mark )
			while ( MergeConcave( face ) ) {}
	for ( qhFace* face : cone )
		if ( !face->Mark )
			while ( MergeCoplanar( face ) ) {}
}

void qhConvex::AddVertexToHull( qhVertex *vertex )
{
	qhFace* seed = vertex->ConflictFace;
	vertex->ConflictFace = nullptr;
	Remove( vertex );
	InsertBeforeTail( Vertices, vertex );

	qhArray<qhHalfEdge*> horizon;
	qhArray<qhFace*> cone;
	BuildHorizon( horizon, vertex, seed, nullptr );
	BuildCone( cone, horizon, vertex );
	MergeFaces( cone );
	ResolveVertices( cone );
	ResolveFaces( cone );
}

void qhConvex::Construct( const qhArray<qhVector3> &points, int maxVertices )
{
	int count = points.Size();
	if ( count < 4 )
		return;

	if ( VertexPool.Data )
	{
		this->~qhConvex();
		new ( this ) qhConvex();
	}

	qhVector3 origin = points[0];
	qhArray<qhVector3> local;
	local.Reserve( count );

	for ( qhVector3 p : points )
		local.PushBack( p - origin );

	AllocateMemory( count );
	ComputeTolerance( count, local.begin() );

	if ( !BuildInitialHull( count, local.begin() ) )
		return;

	int remaining = maxVertices > 0 ? std::max( 0, maxVertices - 4 ) : INT_MAX;

	while ( remaining-- > 0 )
	{
		qhVertex* vertex = NextConflictVertex();

		if ( !vertex )
			break;

		AddVertexToHull( vertex );
	}

	CleanHull( origin );
}

template <class T>
static void ConstructPacked( qhConvex &hull, int count, const T *xyz, int maxVertices )
{
	qhArray<qhVector3> points;
	points.Reserve( count );

	for ( int i = 0; i < count; ++i, xyz += 3 )
		points.PushBack( { float( xyz[0] ), float( xyz[1] ), float( xyz[2] ) } );

	hull.Construct( points, maxVertices );
}

void qhConvex::Construct( int count, const float *xyz, int maxVertices )
{
	ConstructPacked( *this, count, xyz, maxVertices );
}

void qhConvex::Construct( int count, const double *xyz, int maxVertices )
{
	ConstructPacked( *this, count, xyz, maxVertices );
}

template void qhArray<qhFace*>::PushBack( qhFace *const & );

void *qhDefaultAlloc( std::size_t bytes, std::size_t alignment )
{
#ifdef _WIN32
	return _aligned_malloc( bytes, alignment );
#else
	return std::aligned_alloc( alignment, ( bytes + alignment - 1 ) & ~( alignment - 1 ) );
#endif
}

void qhDefaultFree( void *ptr )
{
#ifdef _WIN32
	_aligned_free( ptr );
#else
	std::free( ptr );
#endif
}

decltype( &qhDefaultAlloc ) qhAllocHook = qhDefaultAlloc;
decltype( &qhDefaultFree ) qhFreeHook = qhDefaultFree;

void *qhAlloc( std::size_t bytes, std::size_t alignment )
{
	return qhAllocHook( bytes, alignment );
}

void qhFree( void *ptr )
{
	qhFreeHook( ptr );
}
