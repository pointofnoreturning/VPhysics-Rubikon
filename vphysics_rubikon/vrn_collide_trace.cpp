//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#include "tier1/strtools.h"
#include "vrn_collide_trace.h"
#include "vrn_source1_trace.h"
#include "vrn_trace_visualizer.h"
#include "vrn_physcollide.h"
#include "vrn_util.h"
#include "rubikon/bvh.h"
#include "rubikon/serialize.h"
#include "rubikon/rnmath.inl"
#include "gametrace.h"
#include <algorithm>

static RnVector3 TransformVertex( const matrix3x4_t& matrix, RnVector3 p )
{
	Vector out;
	VectorTransform( VrnToSource::Unitless( p ), matrix, out );
	return SourceToVrn::Unitless( out );
}

static std::vector<RnVector3> TransformHull( const RnHull& hull, const matrix3x4_t& matrix )
{
	std::vector<RnVector3> points( hull.vertexCount );

	for ( int i = 0; i < hull.vertexCount; ++i )
		points[i] = TransformVertex( matrix, hull.vertices.Get()[i] );

	return points;
}

struct MovingShape
{
	RnVector3 start, extents;
	bool isRay;
	std::vector<RnVector3> points;
};

struct Sweep
{
	trace_t& trace;
	RnVector3 delta;
	float enter = 0, leave = 1;
	RnVector3 normal{};

	// Clip against dot(normal, displacement) <= gap.
	bool Clip( RnVector3 axis, float gap, float speed )
	{
		if ( speed == 0 )
			return gap >= 0;

		float t = gap / speed;
		if ( speed > 0 )
		{
			leave = std::min( leave, t );
		}
		else if ( t > enter )
		{
			enter = t;
			normal = axis;
		}

		return enter <= leave && enter < trace.fraction;
	}

	void Hit( unsigned contents, bool solid )
	{
		if ( !( enter < trace.fraction ) )
			return;

		trace.fraction = enter;
		trace.contents = contents;
		trace.startsolid = trace.allsolid = solid;
		trace.endpos = trace.startpos + VrnToSource::Unitless( delta ) * enter;
		trace.plane.normal = VrnToSource::Unitless( normal );
		trace.plane.dist = DotProduct( trace.plane.normal, trace.endpos );
	}

	void Cast( const MovingShape& moving, const RnVector3* points, int count, RnVector3 center, unsigned contents,
		const RnHull* hull = nullptr, const matrix3x4_t* matrix = nullptr )
	{
		CTraceWorldspaceCloud target( points, count );
		CShapeCastResult result;
		RnVector3 start = moving.start - center;
		bool hit = moving.points.empty()
			? HullCastBox( result, start, delta, moving.extents, target )
			: HullCastCloud( result, start, delta,
				CTraceWorldspaceCloud( moving.points.data(), moving.points.size() ), target );

		// Keep the world-space contact and the centered solver inputs.
		if ( hull && moving.points.empty() && VRnTraceVisualizer::IsRecording() )
		{
			if ( hit )
				result.position = moving.start + delta * result.fraction;

			std::vector<Vector> vertices;
			vertices.reserve( count );
			for ( int i = 0; i < count; ++i )
				vertices.push_back( VrnToSource::Unitless( points[i] ) );

			VRnTraceVisualizer::RecordBoxCast( hull, *matrix, VrnToSource::Unitless( moving.start ), VrnToSource::Unitless( delta ),
				VrnToSource::Unitless( moving.extents ), 1, hit, result, VrnToSource::Unitless( result.normal ), VrnToSource::Unitless( start ),
				vertices.data(), count );
		}

		if ( !hit )
			return;

		enter = result.fraction;
		normal = result.normal;
		Hit( contents, result.startSolid );
	}
};

static inline void GetBVHTriangle( const RnBVH* mesh, unsigned index, const matrix3x4_t& matrix,
	RnVector3 (&triangle)[3], RnVector3& center )
{
	int j = 0;
	for ( int vertex : mesh->triangles.Get()[index].indices )
		triangle[j++] = TransformVertex( matrix, mesh->vertices.Get()[vertex].position );

	center = (triangle[0] + triangle[1] + triangle[2]) * (1.f/3);
	for ( RnVector3& p : triangle )
		p -= center;
}

template<class Visit>
static inline void QueryBVH( const RnBVH* mesh, RnVector3 lo, RnVector3 hi, Visit visit )
{
	std::vector<unsigned> stack{ 0 };

	while ( !stack.empty() )
	{
		unsigned index = stack.back();
		stack.pop_back();
		const RnBVHNode& node = mesh->nodes.Get()[index];
		if ( lo.Exceeds( node.maxs ) || node.mins.Exceeds( hi ) )
			continue;

		if ( !node.IsLeaf() )
		{
			stack.push_back( index + node.Value() );
			stack.push_back( index + 1 );
			continue;
		}

		for ( unsigned i = 0; i < node.Value(); ++i )
			visit( node.firstTriangle + i );
	}
}

static void CastModel( const MovingShape& moving, RnVector3 delta, const CPhysCollide& model, const Vector& origin,
	const QAngle& angles, unsigned mask, IConvexInfo* info, trace_t& trace )
{
	matrix3x4_t matrix;
	AngleMatrix( angles, origin, matrix );
	RnTransform frame{ SourceToVrn::Unitless( origin ), SourceToVrn::Angle( angles ) };

	for ( RnHull* hull : model.hulls )
	{
		unsigned contents = info ? info->GetContents( hull->gameData ) : 1;
		if ( !( contents & mask ) )
			continue;

		Sweep sweep{ trace, delta };
		if ( moving.isRay )
		{
			RnVector3 start = frame.InverseTransformPoint( moving.start );
			RnVector3 direction = frame.InverseRotate( delta );
			int i = 0;

			for ( ; i < hull->faceCount; ++i )
			{
				RnPlane3 plane = hull->planes.Get()[i];
				if ( !sweep.Clip( plane.normal, plane.distance - start.Dot( plane.normal ), direction.Dot( plane.normal ) ) )
				{
					break;
				}
			}

			if ( i == hull->faceCount && sweep.enter < 1 )
			{
				if ( sweep.enter == 0 && direction.LengthSquared() > 0 )
					sweep.normal = -direction / direction.Length();

				sweep.normal = frame.orientation.Rotate( sweep.normal ).UnitOr( {} );
				sweep.Hit( contents, sweep.enter == 0 );
			}
		}
		else if ( hull->vertexCount )
		{
			RnVector3 center = TransformVertex( matrix, hull->centroid );
			// Box casts fold the centroid into the transform. Hull casts
			// subtract it afterwards, which can change support ties.
			matrix3x4_t local = matrix;
			if ( moving.points.empty() )
				MatrixSetColumn( origin - VrnToSource::Unitless( center ), 3, local );

			std::vector<RnVector3> points = TransformHull( *hull, local );
			if ( !moving.points.empty() )
			{
				for ( RnVector3& p : points )
					p -= center;
			}

			sweep.Cast( moving, points.data(), hull->vertexCount, center, contents, hull, &matrix );
		}
	}

	if ( model.meshes.empty() )
		return;

	unsigned contents = info ? info->GetContents( 0 ) : 1;
	if ( !( contents & mask ) )
		return;

	RnVector3 low = -moving.extents, high = moving.extents;
	if ( !moving.points.empty() )
	{
		low = high = moving.points.front();

		for ( RnVector3 p : moving.points )
		{
			low = low.Min( p );
			high = high.Max( p );
		}
	}

	RnVector3 end = moving.start + delta;
	RnVector3 padding{ .25f, .25f, .25f };
	Vector mins, maxs;
	ITransformAABB( matrix, VrnToSource::Unitless( moving.start.Min( end ) + low - padding ),
		VrnToSource::Unitless( moving.start.Max( end ) + high + padding ), mins, maxs );

	RnVector3 lo = SourceToVrn::Unitless( mins ), hi = SourceToVrn::Unitless( maxs );

	for ( RnBVH* mesh : model.meshes )
	{
		if ( !mesh->triangleCount )
			continue;

		QueryBVH( mesh, lo, hi, [&]( unsigned index )
		{
			RnVector3 triangle[3], center;
			GetBVHTriangle( mesh, index, matrix, triangle, center );
			Sweep{ trace, delta }.Cast( moving, triangle, 3, center, contents );
		} );
	}
}

static void InitTrace( trace_t& trace, const Vector& start, const Vector& end )
{
	V_memset( &trace, 0, sizeof( trace ) );
	trace.fraction = 1;
	trace.surface.name = "**empty**";
	trace.startpos = start;
	trace.endpos = end;
}

void VRnTrace::CastRay( const Ray_t& ray, unsigned mask, IConvexInfo* info, const CPhysCollide* target,
	const Vector& origin, const QAngle& angles, trace_t* trace )
{
	Vector start = ray.m_Start + ray.m_StartOffset;
	InitTrace( *trace, start, start + ray.m_Delta );
	// Solver hits can supply a plane at fraction one. Hull ray clipping
	// excludes that endpoint separately.
	trace->fraction = FLT_MAX;

	MovingShape moving{ SourceToVrn::Unitless( ray.m_Start ), SourceToVrn::Unitless( ray.m_Extents ), ray.m_IsRay, {} };
	CastModel( moving, SourceToVrn::Unitless( ray.m_Delta ), *target, origin, angles, mask, info, *trace );

	if ( trace->fraction == FLT_MAX )
		trace->fraction = 1;
}

void VRnTrace::CollideShapeVsShape( const Vector& start, const Vector& end, const CPhysCollide* moving,
	const QAngle& sweepAngles, const CPhysCollide* target, const Vector& origin, const QAngle& angles, trace_t* trace )
{
	InitTrace( *trace, start, end );
	if ( !moving->meshes.empty() )
	{
		Warning( "TraceCollide: Sweeping a mesh collide is unsupported, only its hulls will be swept.\n" );
	}

	matrix3x4_t matrix;
	AngleMatrix( sweepAngles, matrix );

	for ( RnHull* hull : moving->hulls )
	{
		if ( !hull->vertexCount )
			continue;

		MovingShape shape{ SourceToVrn::Unitless( start ), {}, false, TransformHull( *hull, matrix ) };
		CastModel( shape, SourceToVrn::Unitless( end - start ), *target, origin, angles, ~0u, nullptr, *trace );
	}
}
