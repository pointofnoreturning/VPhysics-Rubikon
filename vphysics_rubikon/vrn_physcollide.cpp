//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#include "vrn_object.h"
#include "vrn_surfaceprops.h"
#include "rubikon/contact.h"
#include "rubikon/hullshape.h"
#include "rubikon/rnmath.inl"
#include "tier0/dbg.h"
#include "vrn_physcollide.h"
#include "vrn_collide_trace.h"
#include "vrn_util.h"
#include "gametrace.h"
#include "rubikon/bvh.h"
#include "rubikon/serialize.h"

CPhysCollide::CPhysCollide()
{
}

CPhysCollide::CPhysCollide( std::vector<RnHull*, std::allocator<RnHull*> > arg0, float arg1, RnVector3 const& arg2 )
{
	hulls = std::move( arg0 );
	volume = arg1;
	center = arg2;
}

CPhysCollide::CPhysCollide( std::vector<RnBVH*, std::allocator<RnBVH*> > arg0, float arg1, RnVector3 const& arg2 )
{
	meshes = std::move( arg0 );
	volume = arg1;
	center = arg2;
}

CPhysCollide::~CPhysCollide()
{
	for ( RnHull* h : hulls )
		rnDestroyHull( h );

	for ( RnBVH* m : meshes )
		rnDestroyBVH( m );
}

void CPhysCollide::SetHullMaterials( std::vector<VRnShapeMaterials, std::allocator<VRnShapeMaterials> > arg0 )
{
	if ( arg0.size() != hulls.size() )
		arg0.clear();

	hullMaterials = std::move( arg0 );
}

void CPhysCollide::SetBVHMaterials( std::vector<VRnShapeMaterials, std::allocator<VRnShapeMaterials> > arg0 )
{
	if ( arg0.size() != meshes.size() )
		arg0.clear();

	meshMaterials = std::move( arg0 );
}

const VRnShapeMaterials* CPhysCollide::GetHullMaterials( unsigned long arg0 ) const
{
	return arg0 < hullMaterials.size() && !hullMaterials[arg0].indices.empty()
		? &hullMaterials[arg0]
		: nullptr;
}

const VRnShapeMaterials* CPhysCollide::GetBVHMaterials( unsigned long arg0 ) const
{
	return arg0 < meshMaterials.size() && !meshMaterials[arg0].indices.empty()
		? &meshMaterials[arg0]
		: nullptr;
}

int VRnShapeMaterials::GetMaterial( int arg0 ) const
{
	if ( indices.size() == 1 )
		return indices.front();

	return arg0 >= 0 && size_t( arg0 ) < indices.size() ? indices[arg0] : 0;
}

VRnShapeMaterials::VRnShapeMaterials( std::vector<unsigned char, std::allocator<unsigned char> > arg0 )
{
	indices = std::move( arg0 );
}

RnHull* InflateHull( const RnHull* hull, float amount )
{
	std::vector<RnVector3> points;
	points.reserve( hull->edgeCount );

	for ( int i = 0; i < hull->faceCount; ++i )
	{
		RnVector3 offset = hull->planes.Get()[i].normal * amount;
		int first = hull->faceEdges.Get()[i], index = first;

		for ( int j = 0; j < hull->edgeCount; ++j )
		{
			const RnHull::HalfEdge& edge = hull->edges.Get()[index];
			points.push_back( hull->vertices.Get()[edge.origin] + offset );
			index = edge.next;
			if ( index == first )
				break;
		}
	}

	RnHull* inflated = rnCreateHull( int(points.size()), points.data() );
	if ( inflated )
		inflated->gameData = hull->gameData;

	return inflated;
}

void CPhysCollide::OutputDebugInfo() const
{
	Msg( "CollisionModel: Compact Surface: %d convex pieces\n", int(hulls.size()) );
}

RnBounds3 CPhysCollide::ComputeLocalBounds() const
{
	RnVector3 lo{FLT_MAX,FLT_MAX,FLT_MAX}, hi = -lo;
	auto include = [&]( const RnBounds3& b )
	{
		lo = lo.Min( b.mins );
		hi = hi.Max( b.maxs );
	};

	for ( RnHull* h : hulls )
		include(h->bounds);

	for ( RnBVH* mesh : meshes )
		include(mesh->bounds);

	return {lo,hi};
}

void CPhysCollide::ComputeOrthographicAreas( float epsilon )
{
	RnBounds3 bounds = ComputeLocalBounds();
	Vector lo = VrnToSource::Unitless( bounds.mins ), hi = VrnToSource::Unitless( bounds.maxs );

	float step = std::fmax( 0.0001f, std::sqrt( epsilon ) );
	Vector result;

	for ( int i = 0; i < 3; ++i )
	{
		int u = ( i + 1 ) % 3, v = ( i + 2 ) % 3;
		int hits = 0, samples = 0;
		Vector start, end;
		start[i] = lo[i] - 1;
		end[i] = hi[i] + 1;

		for ( float x = lo[u] + step * 0.5f; x < hi[u] && x + step > x; x += step )
		{
			start[u] = end[u] = x;

			for ( float y = lo[v] + step * 0.5f; y < hi[v] && y + step > y; y += step )
			{
				start[v] = end[v] = y;
				Ray_t ray;
				ray.Init( start, end );
				trace_t trace;
				VRnTrace::CastRay( ray, ~0u, nullptr, this, vec3_origin, vec3_angle, &trace );
				if ( trace.DidHit() )
					++hits;

				++samples;
			}
		}

		result[i] = float( hits ) / std::max( 1, samples );
	}

	areas = SourceToVrn::Unitless( result );
}

float CPhysCollide::ComputeOrthographicArea( const RnVector3& dir ) const
{
	RnBounds3 b = ComputeLocalBounds();
	if ( b.mins.Exceeds( b.maxs ) )
		return 0;

	RnVector3 d = b.maxs - b.mins;
	RnVector3 n = dir.Abs();
	return n.x*d.y*d.z*areas.x + n.y*d.x*d.z*areas.y + n.z*d.x*d.y*areas.z;
}

int GetContactSurfaceProp( const RnContact& c, const RnManifold& m, bool second )
{
	RnBody* body = c.bodies[second];
	CPhysicsObject* object = ObjectFromBody(body);
	int fallback = object ? object->GetMaterialIndex() : 0;
	RnShape* shape = c.shapes[second];
	const VRnShapeMaterials* materials = shape ? shape->surfaceMaterials : nullptr;
	if ( !materials || materials->indices.empty() )
		return fallback;

	int face = -1;
	if ( materials->indices.size() > 1 )
	{
		if ( shape->type == RnShapeType::Mesh && m.pointCount > 0 )
		{
			face = m.points[0].triangleIndex;
		}
		else if ( shape->type == RnShapeType::Hull )
		{
			RnHull* hull = static_cast<RnHullShape*>(shape)->GetHull();
			RnVector3 normal = body->transform.InverseRotate( second ? -m.normal : m.normal );
			if ( m.pointCount <= 0 )
			{
				face = hull->FindSupportFace(normal);
			}
			else
			{
				RnVector3 point{};

				for ( int i = 0; i < m.pointCount; ++i )
					point += (second ? m.points[i].localPointB : m.points[i].localPointA);

				point /= float(m.pointCount);
				RnPlane3* planes = hull->planes.Get();
				auto distance = [&]( int i )
				{
					return planes[i].normal.Dot( point )-planes[i].distance;
				};

				float nearest = -FLT_MAX, best = -FLT_MAX;

				for ( int i = 0; i < hull->faceCount; ++i )
					nearest = std::max(nearest,distance(i));

				for ( int i = 0; i < hull->faceCount; ++i )
				{
					if ( distance(i) < nearest-0.25f )
						continue;

					float alignment = planes[i].normal.Dot( normal );
					if ( alignment > best )
					{
						best = alignment;
						face = i;
					}
				}
			}
		}
	}

	int id = materials->GetMaterial(face);
	if ( !id )
		return fallback;

	IVRnMaterial* prop = s_SurfaceProps.GetIVPMaterial( s_SurfaceProps.RemapIVPMaterialIndex(id) );

	int result = s_SurfaceProps.GetIVPMaterialIndex( prop );
	return result < 0 ? fallback : result;
}
