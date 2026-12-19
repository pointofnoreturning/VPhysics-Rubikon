//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#include "meshcontact.h"
#include "rubikon/geometry.inl"
#include "rubikon/body.h"
#include "capsuleshape.h"
#include "contactgeometry.h"
#include "rubikon/hullshape.h"
#include "rubikon/meshshape.h"
#include "geometry.h"
#include "rubikon/sphereshape.h"
#include <numeric>

constexpr float MatchCosine = 0.995f;
using Manifolds = RnArray<RnManifold>;

static void MatchPoints( RnManifold& m, const RnManifold& old )
{
	bool used[4]{};
	int unmatched[4], count = 0;
	auto transfer = [&]( RnManifoldPoint& p, int j ) {
		p.normalImpulse = old.points[j].normalImpulse;
		p.isNew = false;
		used[j] = true;
	};

	for ( int i = 0; i < m.pointCount; ++i )
	{
		RnManifoldPoint& p = m.points[i];
		int j = 0;

		while ( j < old.pointCount && ( p.triangleIndex != old.points[j].triangleIndex ||
		                                p.featureKey != old.points[j].featureKey ) )
			++j;

		if ( j < old.pointCount )
			transfer( p, j );
		else
			unmatched[count++] = i;
	}

	// Reserve exact matches before attempting to bridge triangle boundaries.
	for ( int i = 0; i < count; ++i )
	{
		RnManifoldPoint& p = m.points[unmatched[i]];
		int best = -1;
		float distance = FLT_MAX;

		for ( int j = 0; j < old.pointCount; ++j )
		{
			if ( used[j] )
				continue;

			const RnManifoldPoint& q = old.points[j];
			RnVector3 a = p.localPointA - q.localPointA, b = p.localPointB - q.localPointB;
			float da = a.LengthSquared(), db = b.LengthSquared();

			if ( da <= RnGeometryMath::LinearSlop / 2 && db <= RnGeometryMath::LinearSlop / 2 && da + db < distance )
			{
				best = j;
				distance = da + db;
			}
		}

		if ( best >= 0 )
			transfer( p, best );
	}

	rnProjectFriction( m, old );
}

void RnMeshContact::MatchManifolds( Manifolds& current, const Manifolds& previous, RnArray<int>* matches )
{
	if ( matches )
		matches->assign( current.Count(), -1 );

	RnArray<bool> used( previous.size() );

	for ( size_t i = 0; i < current.size(); ++i )
		for ( size_t j = 0; j < previous.size(); ++j )
			if ( !used[j] && current[i].normal.Dot( previous[j].normal ) >= MatchCosine )
			{
				MatchPoints( current[i], previous[j] );

				if ( matches )
					matches->first[i] = int(j);

				used[j] = true;
				break;
			}
}

RnMeshContact::RnMeshContact( RnWorld* owner, RnShape* convex, RnShape* mesh )
	: RnContact( owner, RnContactType::Mesh, convex, mesh )
	, cachedBounds{ {FLT_MAX,FLT_MAX,FLT_MAX}, {-FLT_MAX,-FLT_MAX,-FLT_MAX} }
{
	manifolds.Reserve( 3 );
}

void RnMeshContact::RefreshCache()
{
	RnBody& body = *bodies[0];
	RnQuaternion q = body.sweepOrientation;
	RnTransform start{ body.sweepCenter - q.Rotate( body.localMassCenter ), q };
	RnBounds3 first = shapes[0]->ComputeBounds( start );
	RnBounds3 last = shapes[0]->ComputeBounds( body.transform );
	RnVector3 lo = first.mins.Min( last.mins ), hi = first.maxs.Max( last.maxs );

	if ( !cachedBounds.mins.Exceeds( lo ) && !hi.Exceeds( cachedBounds.maxs ) )
		return;

	constexpr float extension = 4.f + RnGeometryMath::HullRadius;
	RnVector3 margin{extension,extension,extension};
	RnBounds3 expanded{ lo - margin, hi + margin };
	RnTransform& t = bodies[1]->transform;
	q = t.orientation;
	RnTransform inverse{ t.InverseRotate( -t.position ), q.Conjugate() };
	RnArray<int> hits;
	static_cast<RnMeshShape*>(shapes[1])->Query( hits, RnGeometryMath::TransformBounds( expanded, inverse, 0 ) );

	// BVH traversal emits increasing triangle indices. Keep each surviving simplex and SAT axis.
	RnArray<RnContactCache> next;
	next.resize( hits.Count() );

	int old = 0;

	for ( int i = 0; i < hits.Count(); ++i )
	{
		while ( old < triangles.Count() && triangles[old] < hits[i] )
			++old;

		if ( old < triangles.Count() && triangles[old] == hits[i] )
			next[i] = caches[old];
	}

	std::swap( triangles, hits );
	std::swap( caches, next );
	cachedBounds = expanded;
}

float RnMeshContact::ComputeTOI( const RnSweep& a, const RnSweep& b, float maxTime )
{
	RefreshCache();

	for ( int* i = triangles.first; i != triangles.last; ++i )
	{
		RnVector3 points[3];
		static_cast<RnMeshShape*>(shapes[1])->GetTriangle( points, *i );
		RnTOIProxy triangle( 3, points, RnGeometryMath::HullRadius, nullptr );

		RnTOIQuery query = rnTOI( a, shapes[0]->GetTOIProxy(), b, triangle, maxTime, 32 );
		maxTime = std::min( maxTime, ComputeSafeTOI( query, a, b ) );
	}

	return maxTime;
}

void RnMeshContact::BuildTriangleManifolds( Manifolds& out )
{
	RnTransform& a = bodies[0]->transform;
	RnTransform& b = bodies[1]->transform;
	out.Reserve( triangles.Count() );

	RnVector3 center = b.InverseTransformPoint( shapes[0]->ComputeCentroid( a ) );

	for ( int i = 0; i < triangles.Count(); ++i )
	{
		RnManifold m{};
		rnClearManifold( m );

		int index = triangles[i];
		RnVector3 p[3];
		static_cast<RnMeshShape*>(shapes[1])->GetTriangle( p, index );

		RnVector3 edge1 = p[1] - p[0], edge2 = p[2] - p[0];

		if ( edge1.Cross( edge2 ).Dot( center - p[0] ) < 0 )
			continue;

		if ( shapes[0]->type == RnShapeType::Sphere )
		{
			RnSphere sphere = static_cast<RnSphereShape*>(shapes[0])->GetSphere( a );

			for ( RnVector3& v : p )
				v = b.TransformPoint( v );

			RnVector3 closest = rnClosestPointOnTriangle( p[0], p[1], p[2], sphere.center );
			RnContactGeometry::Rounded( m, a, sphere.center, sphere.radius, b, closest, 0, caches[i], index, RnGeometryMath::HullRadius );
		}
		else
		{
			RnTriangleHull triangle( p[0], p[1], p[2] );

			if ( shapes[0]->type == RnShapeType::Capsule )
				RnContactGeometry::CapsuleHull( m, a, static_cast<RnCapsuleShape*>(shapes[0])->GetCapsule(),
				             b, &triangle.hull, caches[i], index );
			else
				rnCollide( m, a, static_cast<RnHullShape*>(shapes[0])->GetHull(),
				           b, &triangle.hull, caches[i].sat, index );
		}

		if ( m.pointCount )
			out.PushBack( m );
	}
}

void RnMeshContact::CullInternalContactManifolds( RnTransform const& a, RnTransform const& b, RnBVH const* mesh, Manifolds& contacts )
{
	// The separate query path tags the first point by triangle feature.
	Manifolds kept;
	RnArray<int> covered, candidates;
	RnArray<float> depths;

	for ( int i = 0; i < int(contacts.size()); ++i )
	{
		RnManifold& m = contacts[i];
		int feature = m.points[0].triangleFeature;

		if ( feature == 7 )
		{
			covered.PushBack( m.points[0].triangleIndex );
			kept.PushBack( m );
		}
		else if ( feature >= 1 && feature <= 6 )
		{
			candidates.PushBack( i );
		}
		else
		{
			kept.PushBack( m );
		}

		float depth = FLT_MAX;

		for ( int j = 0; j < m.pointCount; ++j )
		{
			RnManifoldPoint& p = m.points[j];
			RnVector3 delta = b.TransformPoint( p.localPointB ) - a.TransformPoint( p.localPointA );
			depth = std::min( depth, delta.Dot( m.normal ) );
		}

		depths.PushBack( depth );
	}

	std::sort( candidates.begin(), candidates.end(), [&]( int x, int y ) {
		if ( depths[x] == depths[y] )
			return contacts[x].points[0].triangleIndex < contacts[y].points[0].triangleIndex;

		return depths[x] < depths[y];
	} );

	const RnBVH::Triangle* faces = mesh->triangles.Get();

	for ( int i : candidates )
	{
		RnManifoldPoint& p = contacts[i].points[0];
		const int* ids = faces[p.triangleIndex].indices;
		int f = p.triangleFeature - 1;
		bool internal = false;

		for ( int other : covered )
		{
			const int* t = faces[other].indices;
			auto contains = [&]( int vertex ) { return t[0] == vertex || t[1] == vertex || t[2] == vertex; };

			if ( contains( ids[f%3] ) && ( f < 3 || contains( ids[(f+1)%3] ) ) )
			{
				internal = true;
				break;
			}
		}

		covered.PushBack( p.triangleIndex );

		if ( !internal )
			kept.PushBack( contacts[i] );
	}

	std::swap( contacts, kept );
}

void RnMeshContact::BuildTriangleClusters( RnArray<RnCluster>& clusters, const Manifolds& contacts )
{
	clusters.clear();
	clusters.Reserve( 3 );

	int count = int(contacts.size());
	if ( !count )
		return;

	int first = 0, second = 0;
	float minimum = MatchCosine;

	for ( int i = 0; i < count; ++i )
		for ( int j = i+1; j < count; ++j )
		{
			float d = contacts[i].normal.Dot( contacts[j].normal );

			if ( d < minimum )
			{
				first = i;
				second = j;
				minimum = d;
			}
		}

	clusters.PushBack( {contacts[first].normal, {}} );

	if ( first == second )
	{
		clusters[0].indices.resize( count );
		std::iota( clusters[0].indices.begin(), clusters[0].indices.end(), 0 );
		return;
	}

	clusters.PushBack( {contacts[second].normal, {}} );

	RnVector3 axis = clusters[0].normal.Cross( clusters[1].normal ).Unit();
	int third = -1;
	float maximum = 0;

	for ( int i = 0; i < count; ++i )
	{
		float d = std::abs( axis.Dot( contacts[i].normal ) );

		if ( i != first && i != second && d > maximum )
		{
			third = i;
			maximum = d;
		}
	}

	if ( third >= 0 )
		clusters.PushBack( {contacts[third].normal, {}} );

	RnArray<int> assignment( count, -1 );

	for ( int pass = 0; pass < 4; ++pass )
	{
		bool changed = false;

		for ( int i = 0; i < count; ++i )
		{
			int best = 0;

			for ( int j = 1; j < int(clusters.size()); ++j )
				if ( contacts[i].normal.Dot( clusters[j].normal ) > contacts[i].normal.Dot( clusters[best].normal ) )
					best = j;

			clusters[best].indices.PushBack( i );
			changed |= assignment[i] != best;
			assignment[i] = best;
		}

		if ( !changed )
			break;

		for ( RnMeshContact::RnCluster& c : clusters )
		{
			RnVector3 sum{};

			for ( int i : c.indices )
				sum += contacts[i].normal;

			c.normal = sum.Unit();
			// A changed fourth pass also clears the lists before empty clusters are removed.
			c.indices.clear();
		}
	}

	for ( int i = int(clusters.size())-1; i >= 0; --i )
		if ( clusters[i].indices.empty() )
		{
			if ( i != int(clusters.size())-1 )
				clusters[i] = std::move( clusters.back() );

			clusters.pop_back();
		}
}

// Keep a support point, the longest span, then points that add enough projected area.
static int Reduce( RnArray<RnManifoldPoint>& points, RnTransform const& t, RnVector3 n, RnVector3 tangent )
{
	auto point = [&]( int i ) { return t.TransformPoint( points[i].localPointA ); };
	auto select = [&]( int first, auto score ) {
		float maximum = -FLT_MAX;
		int best = first;

		for ( int i = first; i < int(points.size()); ++i )
		{
			float s = score( point(i) );

			if ( s > maximum )
			{
				maximum = s;
				best = i;
			}
		}

		std::swap( points[first], points[best] );
		return maximum;
	};

	if ( points.size() <= 1 )
		return int(points.size());

	// Rotate by 15 degrees using the sine and cosine of the half angle.
	RnVector3 axis = n * RnGeometryMath::SinHalfContactAngle;
	RnVector3 direction = RnQuaternion{axis.x,axis.y,axis.z,RnGeometryMath::CosHalfContactAngle}.Rotate( tangent );
	select( 0, [&]( RnVector3 p ) { return direction.Dot( p ); } );

	RnVector3 a = point(0);
	float span = select( 1, [&]( RnVector3 p ) { return (p - a).Length(); } );

	if ( span < RnGeometryMath::LinearSlop )
		return 1;

	if ( points.size() == 2 )
		return 2;

	RnVector3 b = point(1);
	float minimum = 0.0625f*span;
	float area = select( 2, [&]( RnVector3 p ) { return (a - p).Cross( b - p ).Length(); } );

	if ( area < minimum )
		return 2;

	if ( points.size() == 3 )
		return 3;

	RnVector3 c = point(2);
	RnVector3 normal = (a - c).Cross( b - c ).Unit();
	float extra = select( 3, [&]( RnVector3 p ) {
		auto side = [&]( RnVector3 x, RnVector3 y ) { return normal.Dot( (x - p).Cross( y - p ) ); };
		return -std::min( {side(a,b), side(b,c), side(c,a)} );
	} );
	return extra < minimum ? 3 : 4;
}

void RnMeshContact::BuildClusterManifolds( const RnArray<RnCluster>& clusters, const Manifolds& contacts )
{
	Manifolds next;
	next.Reserve( clusters.size() );

	for ( const RnMeshContact::RnCluster& cluster : clusters )
	{
		RnArray<RnManifoldPoint> points;

		for ( int i : cluster.indices )
		{
			const RnManifold& m = contacts[i];
			points.Append( m.points, m.points + m.pointCount );
		}

		if ( points.empty() )
			continue;

		RnManifold& m = next.emplace_back();
		RnContactGeometry::Begin( m, RnManifold{}, {}, cluster.normal );

		RnTransform& t = bodies[0]->transform;
		m.pointCount = Reduce( points, t, m.normal, m.tangents[0] );

		for ( int i = 0; i < m.pointCount; ++i )
		{
			m.points[i] = points[i];
			m.worldPoint += t.TransformPoint( points[i].localPointA );
		}

		m.worldPoint /= float(m.pointCount);
	}

	MatchManifolds( next, manifolds, nullptr );
	manifolds.Reserve( int(next.size()) );
	manifolds.clear();

	for ( RnManifold& m : next )
		manifolds.PushBack( m );
}

void RnMeshContact::Collide()
{
	RefreshCache();
	Manifolds contacts;
	BuildTriangleManifolds( contacts );
	RnArray<RnCluster> clusters;
	BuildTriangleClusters( clusters, contacts );
	BuildClusterManifolds( clusters, contacts );
}

RnMeshContact::~RnMeshContact() = default;
