//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#include "vrn_source1_trace.h"
#include "vrn_util.h"
#include "tier1/strtools.h"
#include "vphysics_interface.h"

using VRnMath::Normalize;
using VRnMath::Normalized;

// Preserve the first vertex on tied support planes.
RnVector3 CTraceWorldspaceCloud::SupportMap( const RnVector3& direction ) const
{
	int index = 0;
	float best = points[0].Dot( direction );

	for ( int i = 1; i < count; ++i )
	{
		float d = points[i].Dot( direction );
		if ( d > best )
		{
			index = i;
			best = d;
		}
	}

	return points[index];
}

constexpr float margin = 1.0f / 32;
constexpr float infinity = 1e24f;
constexpr float tiny = 1e-8f;

CTraceCone::CTraceCone( const truncatedcone_t& cone, const RnVector3& offset )
	: origin( SourceToVrn::Unitless( cone.origin ) + offset )
	, normal( SourceToVrn::Unitless( cone.normal ) )
	, height( cone.h )
	, theta( cone.theta )
	, base( origin + normal * height )
{
	float angle = theta * SourceToVrn::RadiansPerDegree;
	sine = std::sin( angle );
	radius = height * sine / std::cos( angle );
}

RnVector3 CTraceCone::SupportMap( const RnVector3& direction ) const
{
	RnVector3 d = Normalized( direction );
	float axial = normal.Dot( d );
	if ( axial <= -sine )
		return origin;

	RnVector3 radial = d - normal * axial;
	return Normalize( radial ) <= .0001f ? base : base + radial * radius;
}

// Offset is relative to the center. Position stays in the caller's frame.
void CastSphereRay( CShapeCastResult& result, const RnVector3& offset, const RnVector3& start, const RnVector3& delta, float radius )
{
	float speed = delta.LengthSquared(), d2 = offset.LengthSquared();
	float c = d2 - radius * radius;
	result.fraction = FLT_MAX;
	if ( speed >= FLT_EPSILON * FLT_EPSILON )
	{
		float t = offset.Dot( delta );
		float disc = t*t - c*speed;
		if ( disc < 0 )
			return;

		float f = (-t - std::sqrt( disc )) / speed;
		if ( f >= 0 )
		{
			RnVector3 travel = delta * f;
			result.fraction = f;
			result.position = start + travel;
			result.normal = (offset + travel) * (1 / radius);
			return;
		}
	}

	if ( c <= 0 )
	{
		result.fraction = 0;
		result.position = start;
		result.normal = d2 > FLT_EPSILON ? offset * (1 / std::sqrt( d2 )) : RnVector3{0,0,1};
	}
}

void CastCapsuleRay( CShapeCastResult& result, const RnVector3& start, const RnVector3& delta, const RnVector3* endpoints, float radius )
{
	if ( radius < .00001f )
		return;

	RnVector3 a = endpoints[0], b = endpoints[1];
	RnVector3 edge = b - a, offset = start - a;
	float length = edge.Length(), travel = delta.Length();
	if ( length < .001f )
		return CastSphereRay( result, offset, start, delta, radius );

	RnVector3 u = edge * (1 / length);
	float x = u.Dot( offset ), dx = u.Dot( delta );
	float along = std::clamp( x, 0.f, length );
	if ( travel <= .0001f )
	{
		// The projection multiplies endpoint A itself.
		RnVector3 relative = x > length ? start - b : offset - a * along;
		float d2 = relative.LengthSquared();
		// The stationary path compares squared distance with the unsquared radius.
		result.startSolid = d2 <= radius;
		result.fraction = result.startSolid ? 0 : 1;
		if ( result.startSolid )
		{
			result.position = start;
			if ( d2 > tiny )
			{
				result.normal = relative * (1 / std::sqrt( d2 ));
			}
			else
			{
				RnVector3 n = Normalized( { u.y*u.y*(1-u.z) + u.z, 0, -u.x } );
				result.normal = Normalized( n - u * n.Dot( u ) );
			}
		}

		return;
	}

	auto finish = [&]( float fraction )
	{
		result.fraction = fraction;
		result.position = start + delta * fraction;
		result.normal = Normalized( result.position - (a + u * along) );
	};

	float fraction = 0;
	RnVector3 side = u.Cross( delta * (1 / travel) );
	constexpr float parallelTolerance = 1.f / 32768;
	if ( side.LengthSquared() > parallelTolerance * parallelTolerance )
	{
		side *= (1 / side.Length());
		RnVector3 across = side.Cross( u );
		float z = side.Dot( offset );
		float r2 = radius * radius - z*z;
		if ( r2 <= 0 )
		{
			result.fraction = FLT_MAX;
			return;
		}

		float y = across.Dot( offset ), dy = across.Dot( delta );
		if ( r2 <= (x-along)*(x-along) + y*y )
		{
			fraction = ( -std::sqrt( r2 ) - y ) / dy;
			along = x + std::max( fraction, 0.f ) * dx;
			if ( along < 0 || along >= length )
			{
				along = along < 0 ? 0 : length;
				x -= along;
				float inv = 1 / (dx*dx + dy*dy);
				float t = (dx*x + dy*y) * inv;
				float disc = t*t - (x*x + y*y - r2) * inv;
				if ( disc < 0 )
					return finish( FLT_MAX );

				fraction = -t - std::sqrt( disc );
			}

			if ( fraction < 0 )
				return finish( FLT_MAX );
		}
	}
	else
	{
		RnVector3 radial = offset - u * x;
		float width = radius;

		if ( radial.LengthSquared() >= FLT_EPSILON*FLT_EPSILON )
		{
			RnVector3 n = (radial * (1 / radial.Length())).Cross( u );
			float z = n.Dot( offset );
			float r2 = radius*radius - radial.LengthSquared() - z*z;
			if ( r2 <= 0 )
			{
				along = length;
				return finish( FLT_MAX );
			}

			width = std::sqrt( r2 );
		}

		if ( x < -width )
		{
			fraction = dx >= -(x + width) ? -(x + width) / dx : FLT_MAX;
		}
		else if ( x >= length + width )
		{
			float gap = x - (length + width);
			fraction = -dx >= gap ? -gap / dx : FLT_MAX;
		}
	}

	finish( fraction );
}

void IntersectRayWithCapsule( CShapeCastResult& result, const RnVector3& start, const RnVector3& delta,
	const RnVector3& a, const RnVector3& b, float radius )
{
	RnVector3 endpoints[] = { a, b };
	CastCapsuleRay( result, start, delta, endpoints, radius );
	result.fraction = result.startSolid ? 0 : std::clamp( result.fraction, 0.f, 1.f );
}

class CTraceAABB final : public ITraceObject
{
public:
	CTraceAABB( RnVector3 lo, RnVector3 hi )
		: x{ hi.x, lo.x }
		, y{ hi.y, lo.y }
		, z{ hi.z, lo.z }
	{
	}

	~CTraceAABB() override = default;

	// Signed zeros select opposite corners.
	RnVector3 SupportMap( const RnVector3& d ) const override
	{
		return { x[std::signbit( d.x )], y[std::signbit( d.y )], z[std::signbit( d.z )] };
	}
private:
	float x[2], y[2], z[2];
};

class CTraceRay
{
public:
	CTraceRay( RnVector3 p, RnVector3 d )
	{
		Init( p, d );
	}

	void Init( RnVector3 p, RnVector3 d )
	{
		start = p;
		end = p + d;
		delta = direction = d;
		fraction = 1;
		length = baseLength = Normalize( direction );
		inverseLength = length > 0 ? 1 / length : 0;
	}

	void Reset( float limit )
	{
		fraction = std::min( float( limit + .3125 * inverseLength ), 1.f );
		length = baseLength * fraction;
		end = start + delta * fraction;
	}

	void ShiftByEpsilon( float epsilon )
	{
		length = std::max( 0.f, length - epsilon );
		end = start + direction * length;
	}

	RnVector3 start, end, delta, direction;
	float length, baseLength, inverseLength, fraction;
};

static float Clip( RnVector3 dir, RnVector3 point, RnVector3 normal )
{
	float speed = dir.Dot( normal );
	return speed > 0 ? std::max( 0.f, point.Dot( normal ) ) / speed : infinity;
}

struct simplex_t
{
	RnVector3 p[4];
	int count = 0;

	bool Contains( RnVector3 v ) const
	{
		for ( int i = 0; i < count; ++i )
		{
			if ( (p[i] - v).LengthSquared() <= FLT_EPSILON )
				return true;
		}

		return false;
	}

	void Point( RnVector3 a, RnVector3& axis )
	{
		count = 1;
		axis = p[0] = a;
	}

	bool SolveVoronoiRegion2( RnVector3 a, int keep, RnVector3& axis, bool testPoint = true )
	{
		RnVector3 edge = p[keep] - a;
		if ( testPoint && edge.Dot( a ) >= 0 )
		{
			Point( a, axis );
			return false;
		}

		bool segment = count == 1;
		count = 2;
		p[1-keep] = a;
		RnVector3 n = edge.Cross( a );
		axis = n.Cross( edge );
		if ( n.LengthSquared() > tiny )
			return false;

		axis = edge.Cross( segment ? RnVector3{1,0,1} : RnVector3{0,0,1} );
		if ( !segment && axis.LengthSquared() <= tiny )
			axis = edge.Cross( {1,0,0} );

		return segment;
	}

	// Keep the face winding consistent for the tetrahedron tests.
	void SolveVoronoiRegion3( RnVector3 a, RnVector3& axis )
	{
		RnVector3 b = p[0] - a, c = p[1] - a;
		RnVector3 n = b.Cross( c );
		if ( n.Cross( c ).Dot( a ) < 0 )
		{
			if ( c.Dot( a ) < 0 )
			{
				SolveVoronoiRegion2( a, 1, axis );
				return;
			}
		}
		else if ( b.Cross( n ).Dot( a ) > 0 )
		{
			count = 3;
			p[2] = a;
			axis = -n;
			if ( n.Dot( a ) >= 0 )
			{
				std::swap( p[1], p[2] );
				axis = n;
			}

			return;
		}

		SolveVoronoiRegion2( a, 0, axis );
	}

	// Each bit denotes a visible face incident on the new point.
	bool SolveVoronoiRegion4( RnVector3 a, RnVector3& axis )
	{
		RnVector3 e[3], n[3];

		for ( int i = 0; i < 3; ++i )
			e[i] = p[i] - a;

		int mask = 0;

		for ( int i = 0; i < 3; ++i )
		{
			n[i] = e[i].Cross( e[(i+1)%3] );
			if ( n[i].Dot( a ) < 0 )
				mask |= 1 << i;
		}

		if ( !mask )
		{
			p[3] = a;
			count = 4;
			return true;
		}

		if ( mask == 1 || mask == 2 || mask == 4 )
		{
			if ( mask == 2 )
				p[0] = p[2];

			if ( mask == 4 )
				p[1] = p[2];

			SolveVoronoiRegion3( a, axis );
			return false;
		}

		auto face = [&]( int i )
		{
			p[(i+2)%3] = a;
			axis = -n[i];
			return false;
		};

		auto edge = [&]( int i, bool testPoint )
		{
			if ( i == 2 )
			{
				p[0] = p[2];
				i = 0;
			}

			return SolveVoronoiRegion2( a, i, axis, testPoint );
		};

		auto left = [&]( int i )
		{
			return e[i].Cross( n[i] ).Dot( a ) < 0;
		};

		auto right = [&]( int i )
		{
			return n[i].Cross( e[(i+1)%3] ).Dot( a ) < 0;
		};

		if ( mask == 7 )
		{
			if ( !right( 2 ) && !left( 2 ) )
				return face( 2 );

			if ( !right( 0 ) )
			{
				if ( !left( 0 ) )
					return face( 0 );

				if ( e[0].Dot( a ) < 0 )
					return edge( 0, false );
			}

			if ( left( 1 ) )
			{
				if ( e[1].Dot( a ) < 0 )
					return edge( 1, false );
			}
			else if ( !right( 1 ) )
			{
				return face( 1 );
			}

			return edge( 2, true );
		}

		int shared = mask == 3 ? 1 : mask == 5 ? 0 : 2;
		int prev = (shared+2)%3;
		if ( !right( prev ) )
			return left( prev ) ? edge( prev, true ) : face( prev );

		if ( left( shared ) )
			return edge( shared, true );

		return right( shared ) ? edge( (shared+1)%3, false ) : face( shared );
	}

	bool SolveGJKSet( RnVector3 a, RnVector3& axis )
	{
		switch ( count )
		{
			case 0: Point( a, axis ); return false;
			case 1: return SolveVoronoiRegion2( a, 0, axis );
			case 2: SolveVoronoiRegion3( a, axis ); return false;
			default: return SolveVoronoiRegion4( a, axis );
		}
	}

	bool ClipRayToTetrahedronBase( RnVector3 dir, RnVector3& normal )
	{
		return ClipRayToTetrahedron( dir, true, normal );
	}

	// Only the first clip considers the old base.
	bool ClipRayToTetrahedron( RnVector3 dir, bool base, RnVector3& normal )
	{
		RnVector3 e[3], n[4];

		for ( int i = 0; i < 3; ++i )
			e[i] = p[i] - p[3];

		for ( int i = 0; i < 3; ++i )
			n[i] = e[i].Cross( e[(i+1)%3] );

		n[3] = (p[2] - p[0]).Cross( p[1] - p[0] );
		int best = base ? 3 : 2;
		float dist = Clip( dir, base ? p[0] : p[3], n[best] );

		for ( int i = 0; i < 3; ++i )
		{
			float d = Clip( dir, p[3], n[i] );
			if ( d < dist )
			{
				dist = d;
				best = i;
			}
		}

		count = 3;
		if ( base && dist >= infinity )
		{
			float plane = .5f * (p[1].Dot( n[3] ) + p[0].Dot( n[3] ));
			if ( std::fabs( p[3].Dot( n[3] ) - plane ) < 1e-6f )
				return false;
		}

		normal = n[best];
		if ( best == 3 )
			std::swap( p[1], p[2] );
		else
			p[(best+2)%3] = p[3];

		return true;
	}

	float ClipRayToTriangle( RnVector3 dir ) const
	{
		RnVector3 a = p[0] - p[2], b = p[1] - p[2];
		RnVector3 n = Normalized( a.Cross( b ) );
		RnVector3 edges[] = { Normalized( a.Cross( n ) ), Normalized( n.Cross( b ) ),
			Normalized( (p[1] - p[0]).Cross( n ) ) };

		float dist = infinity;
		int best = 0;

		for ( int i = 0; i < 3; ++i )
		{
			float d = Clip( dir, p[i == 0 ? 0 : 1], edges[i] );
			if ( d < dist )
			{
				dist = d;
				best = i;
			}
		}

		return dist < infinity ? dist + margin / dir.Dot( edges[best] ) : infinity;
	}
};

class CTraceSolver
{
public:
	CTraceSolver( const ITraceObject* a, CTraceRay* sweep, const ITraceObject* b, const RnVector3& initial, float r )
		: axis( initial )
		, moving( a )
		, target( b )
		, ray( sweep )
		, radius( r )
	{
	}

	RnVector3 Support( RnVector3 d ) const
	{
		RnVector3 origin = d.Dot( ray->delta ) > 0 ? ray->end : ray->start;
		return origin + moving->SupportMap( d ) - target->SupportMap( -d );
	}

	float SolveMeshIntersection2D( const simplex_t& s ) const
	{
		return s.ClipRayToTriangle( ray->direction );
	}

	// Walk the hull of the swept Minkowski difference from the
	// origin along the ray. The distance is measured back from the end.
	bool SolveMeshIntersection( simplex_t& s, float& depth )
	{
		RnVector3* p = s.p;
		if ( s.count == 2 && axis.LengthSquared() > 0 )
		{
			RnVector3 extra = Support( -axis );
			if ( !s.Contains( extra ) )
				p[s.count++] = extra;
		}

		if ( s.count < 3 )
			return false;

		RnVector3 n;
		if ( s.count == 3 || !s.ClipRayToTetrahedronBase( ray->direction, n ) )
		{
			depth = SolveMeshIntersection2D( s );
			return true;
		}

		for ( int i = 0; i < 100; ++i )
		{
			Normalize( n );
			RnVector3 a = Support( n );
			if ( n.Dot( a ) <= n.Dot( p[0] ) + 1.f/256 )
			{
				n = (p[1] - p[0]).Cross( p[2] - p[0] );
				depth = Clip( ray->direction, p[0], n );
				if ( p[0].Dot( n ) > 0 )
					std::swap( p[1], p[2] );

				return true;
			}

			p[3] = a;
			s.ClipRayToTetrahedron( ray->direction, false, n );
		}

		return false;
	}

	// Find the adjacent supporting face about the crossed edge.
	float IterateFaceBackup( RnVector3 a, RnVector3 b, RnVector3 outward, float depth, float radius, int remaining )
	{
		RnVector3 point = ray->direction * depth;
		RnVector3 d = outward, third{};

		bool found = false;
		for ( int i = 0; i < 32; ++i )
		{
			RnVector3 c = Support( d );
			if ( c.Dot( d ) - a.Dot( d ) <= .0001f
				|| (c - a).LengthSquared() == 0
				|| (c - b).LengthSquared() == 0 )
			{
				break;
			}

			float gap = c.Dot( outward ) - a.Dot( outward );
			if ( gap >= -.0001f )
			{
				third = c;
				found = true;
			}
			else if ( found )
			{
				break;
			}

			d = Normalized( (a - b).Cross( c - b ) );
			if ( b.Dot( d ) > point.Dot( d ) )
				d = -d;

			if ( gap < 0 )
				break;
		}

		if ( !found )
			return depth;

		RnVector3 face[] = { b, a, third };
		RnVector3 n = (a - b).Cross( third - b );

		if ( b.Dot( n ) > point.Dot( n ) )
			std::swap( face[1], face[2] );

		return BackupRequiredDistanceFromFace( face, depth, radius, remaining, false );
	}

	// Search for a supporting edge incident on the vertex.
	float IterateEdgeBackup( RnVector3 vertex, RnVector3 outward, float depth, float radius, int remaining )
	{
		if ( !remaining )
			return depth;

		RnVector3 other = Support( outward );
		if ( other.Dot( outward ) - vertex.Dot( outward ) <= .0001f )
			return depth;

		// Project the contact point onto the plane perpendicular to the edge.
		RnVector3 point = ray->direction * depth;
		RnVector3 edge = other - vertex;
		RnVector3 side = Normalized( edge.Cross( point - vertex ) );
		RnVector3 d = Normalized( edge.Cross( side ) );
		if ( point.Dot( d ) < 0 )
			d = -d;

		RnVector3 third = Support( d );
		if ( std::fabs( third.Dot( d ) - vertex.Dot( d ) ) < .0001f )
			return BackupRequiredDistanceFromEdge( vertex, other, depth, radius, remaining-1, false );

		// Rotate around the fixed edge until this face supports the hull.
		for ( int i = 0; i < 32; ++i )
		{
			d = Normalized( (third - vertex).Cross( edge ) );
			if ( point.Dot( d ) < 0 )
				d = -d;

			RnVector3 next = Support( d );
			float gap = next.Dot( d ) - other.Dot( d );
			if ( std::fabs( gap ) < .0001f || gap < 0 || d.Dot( outward ) < 0 )
				break;

			third = next;
		}

		RnVector3 face[] = { vertex, other, third };
		RnVector3 n = edge.Cross( third - vertex );
		if ( vertex.Dot( n ) > point.Dot( n ) )
			std::swap( face[1], face[2] );

		return BackupRequiredDistanceFromFace( face, depth, radius, remaining-1, false );
	}

	// The ray starts one edge length plus the margin beyond
	// the current depth, independent of the original sweep length.
	float BackupRequiredDistanceFromEdge( RnVector3 a, RnVector3 b, float depth, float radius, int remaining, bool testFirst = true )
	{
		RnVector3 edge = b - a;
		float length = edge.Length(), span = length + radius;
		RnVector3 start = ray->direction * (depth + span);
		RnVector3 delta = ray->direction * depth - start;
		CShapeCastResult cast;
		IntersectRayWithCapsule( cast, start, delta, a, b, radius );
		RnVector3 hit = cast.position, outward = cast.normal;
		float fraction = cast.fraction;
		if ( fraction >= 1 )
		{
			normal = -ray->direction;
			return depth;
		}

		float t = depth + (1 - fraction) * span;
		normal = -outward;
		if ( !remaining || !length )
			return t;

		RnVector3 u = edge * (1 / length);
		if ( hit.Dot( u ) < a.Dot( u ) )
			return testFirst ? IterateEdgeBackup( a, outward, t, radius, remaining ) : depth;

		if ( hit.Dot( u ) > b.Dot( u ) )
			return IterateEdgeBackup( b, outward, t, radius, remaining );

		RnVector3 d = Normalized( ray->direction.Cross( edge ).Cross( edge ) );
		float speed = d.Dot( ray->direction );
		if ( !speed )
			return t;

		if ( speed < 0 )
		{
			std::swap( a, b );
			d = -d;
		}

		return IterateFaceBackup( a, b, d, t, radius, remaining-1 );
	}

	// Use the far intersection of the ray with the vertex sphere.
	float BackupRequiredDistanceFromVertex( RnVector3 vertex, float depth, float radius )
	{
		RnVector3 start = ray->direction * depth;
		float span = vertex.Dot( ray->direction ) + depth + 2 * radius;
		RnVector3 delta = start + ray->direction * span - start;
		RnVector3 offset = start - vertex;
		float speed = delta.LengthSquared(), t = delta.Dot( offset );
		float c = offset.LengthSquared() - radius*radius;
		float disc = t*t - speed*c;
		if ( disc >= 0 && (speed > 0 || c <= 0) )
		{
			float root = std::sqrt( disc );
			float inv = speed ? 1 / speed : 0;
			float nearHit = (-t - root) * inv, farHit = (-t + root) * inv;
			if ( nearHit <= 1 && farHit >= 0 )
			{
				float f = std::min( farHit, 1.f );
				RnVector3 outward = Normalized( start + delta * f - vertex );
				normal = -outward;
				return IterateEdgeBackup( vertex, outward, std::max( depth, f * delta.Length() ), radius, 32 );
			}
		}

		normal = -ray->direction;
		return depth + radius;
	}

	// An edge changes the contact plane only when the capsule
	// requires more backup than the distance already clipped.
	float TestEdgeAndIterate( RnVector3 a, RnVector3 b, RnVector3 point, float depth, float radius, int remaining )
	{
		CShapeCastResult cast;
		IntersectRayWithCapsule( cast, point, -point, a, b, radius );
		RnVector3 hit = cast.position, outward = cast.normal;
		float fraction = cast.fraction;
		if ( fraction >= 1 )
			return depth;

		float t = (1 - fraction) * point.Length();
		if ( t <= depth )
			return depth;

		normal = -outward;
		if ( !remaining )
			return t;

		RnVector3 edge = Normalized( b - a );
		float projection = hit.Dot( edge );
		if ( projection < a.Dot( edge ) || projection > b.Dot( edge ) )
		{
			RnVector3 vertex = projection < a.Dot( edge ) ? a : b;
			return IterateEdgeBackup( vertex, outward, t, radius, remaining );
		}

		return IterateFaceBackup( a, b, outward, t, radius, remaining-1 );
	}

	float BackupRequiredDistanceFromFace( const RnVector3* p, float depth, float radius, int remaining = 32, bool setNormal = true )
	{
		RnVector3 e[] = { p[1] - p[0], p[2] - p[1], p[0] - p[2] };
		RnVector3 n = Normalized( e[2].Cross( e[0] ) );
		if ( n.LengthSquared() < .5f )
			n = Normalized( e[1].Cross( e[0] ) );

		float dot = n.Dot( ray->direction );
		float t = dot ? (n.Dot( p[0] ) + std::copysign( radius, dot )) / dot : infinity;
		bool valid = dot && !( std::fabs( dot ) <= .001f && t > 2 * ray->length );
		// A fallback point may lie beyond the face. Only an edge hit
		// can extend the backup in that case.
		float backup = valid ? std::max( depth, t ) : depth;
		if ( valid && setNormal )
			normal = dot < 0 ? n : -n;

		if ( !valid || t < depth )
		{
			t = ray->length;

			for ( int i = 0; i < 3; ++i )
				t = std::max( t, ray->direction.Dot( p[i] ) );

			t += radius;
		}

		t = depth + std::max( 0.f, t - depth );
		RnVector3 point = ray->direction * t;
		RnVector3 from = ray->direction * depth;
		float first = 2;
		int edge = -1;

		for ( int i = 0; i < 3; ++i )
		{
			RnVector3 side = Normalized( e[i].Cross( n ) );
			float end = point.Dot( side ), plane = p[i].Dot( side );
			if ( end <= plane )
				continue;

			float start = from.Dot( side );
			float f = plane <= start ? 0 : (plane-start) / (end-start);
			if ( f < first )
			{
				edge = i;
				first = f;
			}
		}

		if ( edge < 0 )
		{
			if ( !setNormal && valid )
				normal = dot < 0 ? n : -n;

			return backup;
		}

		return TestEdgeAndIterate( p[edge], p[(edge+1)%3], point, depth, radius, remaining );
	}

	void CalculateSeparatingPlane( const simplex_t& s )
	{
		const RnVector3* p = s.p;
		if ( s.count > 2 )
		{
			normal = Normalized( (p[2] - p[0]).Cross( p[1] - p[0] ) );
			return;
		}

		normal = -ray->direction;
		if ( s.count == 2 )
		{
			RnVector3 e = p[1] - p[0];
			RnVector3 n = Normalized( e.Cross( ray->direction ).Cross( e ) );
			float dot = n.Dot( ray->direction );
			if ( dot != 0 )
				normal = dot > 0 ? -n : n;
		}
	}

	float BackupRequiredDistanceFromSimplex( const simplex_t& s, float depth, float radius )
	{
		if ( s.count == 3 )
			return BackupRequiredDistanceFromFace( s.p, depth, radius );

		if ( s.count == 2 )
			return BackupRequiredDistanceFromEdge( s.p[0], s.p[1], depth, radius, 32 );

		return BackupRequiredDistanceFromVertex( s.p[0], depth, radius );
	}

	bool ComputeSeparation( const simplex_t& s, float depth )
	{
		float amount = radius + epsilon;
		float required;
		if ( amount <= 0 )
		{
			CalculateSeparatingPlane( s );
			float dot = normal.Dot( ray->direction );
			if ( dot >= 0 )
			{
				distance = ray->length;
				return false;
			}

			required = dot < -.00001f
				? std::min( depth - epsilon / dot, ray->length )
				: BackupRequiredDistanceFromSimplex( s, depth, amount );
		}
		else
		{
			required = BackupRequiredDistanceFromSimplex( s, depth, amount );
		}

		axis = normal;
		distance = ray->length - required;
		if ( distance < 0 )
		{
			distance = 0;
			solid = BackupRequiredDistanceFromSimplex( s, depth, std::max( radius, epsilon * .25f ) ) >= ray->length;
		}

		return distance < ray->length;
	}

	bool Intersect( simplex_t& s )
	{
		float depth = 0;
		if ( ray->length && SolveMeshIntersection( s, depth ) && depth < ray->length )
			ComputeSeparation( s, depth );
		else
			solid = true;

		return true;
	}

	// Refine a separating support point inside the contact margin.
	bool SolveMinDistanceSimplex( simplex_t& s, RnVector3 a, float gap )
	{
		for ( int i = 0; i < 20 && !s.Contains( a ); ++i )
		{
			s.SolveGJKSet( a, axis );

			RnVector3 d = Normalized( -axis );
			RnVector3 next = Support( d );
			gap = std::max( gap, -d.Dot( next ) );
			if ( gap >= radius + epsilon || (gap >= radius && ray->length <= 0) )
				return false;

			if ( s.count == 4 || std::fabs( a.Dot( d ) - next.Dot( d ) ) < .0001f )
				break;

			a = next;
		}

		if ( s.count == 4 )
		{
			separated = false;
			float depth = 0;
			if ( ray->length && SolveMeshIntersection( s, depth ) && depth < ray->length )
				ComputeSeparation( s, depth );
			else if ( gap < radius )
				solid = true;

			return true;
		}

		RnVector3 n = Normalized( axis );
		if ( separated && s.p[0].Dot( n ) >= 0 )
			n = -n;

		if ( gap < radius )
		{
			if ( n.Dot( ray->direction ) > -.001f && ray->length > 0 )
				return ComputeSeparation( s, 0 );

			solid = true;
			distance = 0;
			normal = ray->direction;
			return true;
		}

		if ( ray->length <= 0 || n.Dot( ray->direction ) <= 0 )
			return false;

		bool hit = ComputeSeparation( s, 0 );
		solid = false;
		return hit;
	}

	bool SweepSingleConvex()
	{
		simplex_t s;
		if ( axis.LengthSquared() < FLT_MIN )
			axis = {1,0,0};

		for ( int i = 0; i < 100; ++i )
		{
			RnVector3 d = Normalized( -axis );
			RnVector3 a = Support( d );
			if ( a.LengthSquared() < tiny )
			{
				if ( !shifted && d.Dot( ray->delta ) > 0 )
				{
					shifted = true;
					ray->ShiftByEpsilon( .05f * epsilon );
					return SweepSingleConvex();
				}

				solid = true;
				return true;
			}

			float gap = -d.Dot( a );
			if ( gap > 0 )
			{
				if ( gap >= radius + epsilon || (ray->length <= 0 && radius <= 0) )
					return false;

				separated = true;
				if ( s.count )
					return SolveMinDistanceSimplex( s, a, gap );
			}
			else if ( s.Contains( a ) )
			{
				if ( s.count != 3 )
					return false;

				RnVector3 n = Normalized( (s.p[2] - s.p[0]).Cross( s.p[1] - s.p[0] ) );
				if ( std::fabs( n.Dot( s.p[0] ) ) >= .001f )
					return false;

				RnVector3 extra = Support( n.Dot( d ) > 0 ? -n : n );
				if ( !s.Contains( extra ) )
					s.p[s.count++] = extra;

				return Intersect( s );
			}

			if ( s.SolveGJKSet( a, axis ) || axis.LengthSquared() < tiny )
				return Intersect( s );
		}

		return false;
	}

	bool SolveSweep()
	{
		if ( ray->baseLength > 512 )
		{
			RnVector3 d = Normalized( ray->direction );
			auto limit = [&]( RnVector3 dir )
			{
				return d.Dot( target->SupportMap( -dir ) - (ray->start + moving->SupportMap( dir )) );
			};

			float span = radius + 8 * epsilon;
			float lo = (limit( d ) - span) * ray->inverseLength;
			if ( lo > ray->fraction )
				return false;

			lo = std::max( 0.f, lo );
			float hi = std::clamp( (limit( -d ) + span) * ray->inverseLength, 0.f, 1.f );
			RnVector3 start = ray->start + ray->delta * lo;
			CTraceRay clipped( start, ray->start + ray->delta * hi - start );
			CTraceSolver local( moving, &clipped, target, axis, radius );
			if ( !local.SweepSingleConvex() )
				return false;

			normal = local.normal;
			solid = local.solid;
			fraction = solid ? 0 : lo + local.distance * clipped.inverseLength * (hi-lo);
		}
		else
		{
			if ( !SweepSingleConvex() )
				return false;

			fraction = distance * ray->inverseLength;
		}

		if ( solid && normal.LengthSquared() < .001f )
			normal = ray->direction.LengthSquared() < .001f ? RnVector3{1,0,0} : -ray->direction;

		return true;
	}

	bool SolveSweep( CShapeCastResult& result )
	{
		if ( !SolveSweep() )
			return false;

		result.fraction = fraction;
		result.position = ray->start + ray->delta * fraction;
		result.normal = normal;
		result.startSolid = solid;
		return true;
	}

	RnVector3 axis, normal{};
	unsigned char padding018[16];
	const ITraceObject *moving, *target;
	CTraceRay* ray;
	float distance = 0, fraction = 1, radius, epsilon = margin;
	bool solid = false, shifted = false, separated = false;
};

bool TraceBoxAgainstCone( RnVector3 mins, RnVector3 maxs, const truncatedcone_t& cone )
{
	RnVector3 origin = SourceToVrn::Unitless( cone.origin );
	CTraceAABB box( mins - origin, maxs - origin );
	CTraceCone target( cone, -origin );
	CTraceRay ray( {}, {} );
	CTraceSolver solver( &box, &ray, &target, maxs, 0 );
	CShapeCastResult result;
	return solver.SolveSweep( result ) && result.startSolid;
}

bool HullCastCloud( CShapeCastResult& result, RnVector3 start, RnVector3 delta, const ITraceObject& moving, const ITraceObject& target )
{
	CTraceRay ray( start, delta );
	return CTraceSolver( &moving, &ray, &target, start, 0 ).SolveSweep( result );
}

bool HullCastBox( CShapeCastResult& result, RnVector3 start, RnVector3 delta, RnVector3 extents, const ITraceObject& target )
{
	return HullCastCloud( result, start, delta, CTraceAABB( -extents, extents ), target );
}

// Always initialize a full ray, regardless of the maximum fraction.
bool HullCastBox( CShapeCastResult& result, const RnVector3& start, const RnVector3& delta, const RnVector3& extents,
	float /*maxFraction*/, const RnVector3* points, int count )
{
	return HullCastBox( result, start, delta, extents, CTraceWorldspaceCloud( points, count ) );
}
