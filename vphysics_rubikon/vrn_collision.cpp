//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#include "vrn_collision.h"

#include "tier1/strtools.h"
#include "tier1/utlbuffer.h"
#include "tier1/utlbinaryblock.h"
#include "dmxloader/dmxloader.h"
#include "dmxloader/dmxelement.h"
#include "rubikon/serialize.h"
#include "rubikon/bvh.h"
#include "rubikon/rnmath.inl"
#include "vrn_keyparser.h"
#include "vrn_collide_trace.h"
#include "vrn_source1_trace.h"
#include "cmodel.h"
#include "gametrace.h"
#include "vrn_util.h"
#include "rubikon/geometry.inl"
#include "rubikon/mass.h"
#include "mathlib/polyhedron.h"
#include "vphysics/virtualmesh.h"
#include <algorithm>
#include <memory>
#include <mutex>
#include <span>

class CPhysPolysoup
{
public:
	std::vector<RnVector3> vertices;
	std::vector<int> indices;
	std::vector<unsigned char> materials;
};

static RnHull* Hull( CPhysConvex* convex )
{
	return reinterpret_cast<RnHull*>( convex );
}

template<class Emit>
static void Triangulate( const RnHull& hull, int face, Emit emit )
{
	const RnHull::HalfEdge* edges = hull.edges.Get();
	const RnVector3* vertices = hull.vertices.Get();
	int first = hull.faceEdges.Get()[face];
	int b = edges[first].next;

	for ( int c = edges[b].next; c != first; b = c, c = edges[c].next )
		emit( vertices[edges[first].origin], vertices[edges[b].origin], vertices[edges[c].origin] );
}

static CPhysicsCollision s_PhysicsCollision;
EXPOSE_SINGLE_INTERFACE_GLOBALVAR( CPhysicsCollision, IPhysicsCollision, VPHYSICS_COLLISION_INTERFACE_VERSION, s_PhysicsCollision );

CPhysConvex* CPhysicsCollision::ConvexFromVerts( Vector** pVerts, int vertCount )
{
	if ( !pVerts || vertCount < 4 )
		return nullptr;

	std::vector<RnVector3> points( vertCount );

	for ( int i = 0; i < vertCount; ++i )
		points[i] = SourceToVrn::Unitless( *pVerts[i] );

	return reinterpret_cast<CPhysConvex*>( rnCreateHull( vertCount, points.data() ) );
}

CPhysConvex* CPhysicsCollision::ConvexFromPlanes( float* pPlanes, int planeCount, float mergeDistance )
{
	if ( !pPlanes || planeCount < 4 )
		return nullptr;

	CPolyhedron* poly = GeneratePolyhedronFromPlanes( pPlanes, planeCount, std::max( 0.001f, mergeDistance ), false );

	if ( !poly )
		return nullptr;

	CPhysConvex* convex = poly->iVertexCount > 3 ? ConvexFromConvexPolyhedron( *poly ) : nullptr;
	poly->Release();
	return convex;
}

float CPhysicsCollision::ConvexVolume( CPhysConvex* pConvex )
{
	return Hull( pConvex )->volume;
}

float CPhysicsCollision::ConvexSurfaceArea( CPhysConvex* pConvex )
{
	RnHull* hull = Hull( pConvex );
	float area = 0;

	for ( int i = 0; i < hull->faceCount; ++i )
	{
		RnVector3 normal{};
		Triangulate( *hull, i, [&]( RnVector3 a, RnVector3 b, RnVector3 c )
		{
			normal += (b - a).Cross( c - a );
		} );

		area += normal.Length() * 0.5f;
	}

	return area;
}

void CPhysicsCollision::SetConvexGameData( CPhysConvex* pConvex, unsigned int gameData )
{
	reinterpret_cast<RnHull*>( pConvex )->gameData = gameData;
}

void CPhysicsCollision::ConvexFree( CPhysConvex* pConvex )
{
	if ( pConvex )
		rnDestroyHull( Hull( pConvex ) );
}

CPhysConvex* CPhysicsCollision::BBoxToConvex( const Vector& mins, const Vector& maxs )
{
	// Walk each Z face in perimeter order.
	const RnVector3 corners[] = {
		{ maxs.x, maxs.y, maxs.z }, { mins.x, maxs.y, maxs.z },
		{ mins.x, mins.y, maxs.z }, { maxs.x, mins.y, maxs.z },
		{ maxs.x, maxs.y, mins.z }, { mins.x, maxs.y, mins.z },
		{ mins.x, mins.y, mins.z }, { maxs.x, mins.y, mins.z }
	};

	return reinterpret_cast<CPhysConvex*>( rnCreateHull( 8, corners ) );
}

CPhysConvex* CPhysicsCollision::ConvexFromConvexPolyhedron( const CPolyhedron& ConvexPolyhedron )
{
	std::vector<RnVector3> points( ConvexPolyhedron.iVertexCount );

	for ( size_t i = 0; i < points.size(); ++i )
		points[i] = SourceToVrn::Unitless( ConvexPolyhedron.pVertices[i] );

	return reinterpret_cast<CPhysConvex*>( rnCreateHull( points.size(), points.data() ) );
}

void CPhysicsCollision::ConvexesFromConvexPolygon( const Vector& vPolyNormal, const Vector* pPoints, int iPointCount, CPhysConvex** pOutput )
{
}

CPhysPolysoup* CPhysicsCollision::PolysoupCreate()
{
	return new CPhysPolysoup;
}

void CPhysicsCollision::PolysoupDestroy( CPhysPolysoup* pSoup )
{
	delete pSoup;
}

void CPhysicsCollision::PolysoupAddTriangle( CPhysPolysoup* pSoup, const Vector& a, const Vector& b, const Vector& c, int materialIndex7bits )
{
	int base = pSoup->vertices.size();
	pSoup->vertices.insert( pSoup->vertices.end(), { SourceToVrn::Unitless( a ), SourceToVrn::Unitless( b ), SourceToVrn::Unitless( c ) } );
	pSoup->indices.insert( pSoup->indices.end(), { base+2, base+1, base, base, base+1, base+2 } );

	pSoup->materials.push_back( materialIndex7bits & 0x7f );
}

CPhysCollide* CPhysicsCollision::ConvertPolysoupToCollide( CPhysPolysoup* pSoup, bool useMOPP )
{
	if ( !pSoup || useMOPP || pSoup->indices.empty() )
		return nullptr;

	RnBVH* mesh = rnCreateBVH( pSoup->vertices.size(), pSoup->vertices.data(),
		pSoup->indices.size() / 3, pSoup->indices.data() );

	if ( !mesh )
		return nullptr;

	CPhysCollide* model = new CPhysCollide;
	model->meshes.push_back( mesh );
	// The builder reorders triangles. Each original vertex triple shares a material.
	std::vector<unsigned char> materials( mesh->triangleCount );

	for ( int i = 0; i < mesh->triangleCount; ++i )
		materials[i] = pSoup->materials[mesh->triangles.Get()[i].indices[0] / 3];

	model->meshMaterials.emplace_back( std::move( materials ) );
	return model;
}

CPhysCollide* CPhysicsCollision::ConvertConvexToCollide( CPhysConvex** pConvex, int convexCount )
{
	convertconvexparams_t params;
	params.Defaults();
	return ConvertConvexToCollideParams( pConvex, convexCount, params );
}

CPhysCollide* CPhysicsCollision::ConvertConvexToCollideParams( CPhysConvex** pConvex, int convexCount, const convertconvexparams_t& convertParams )
{
	if ( !pConvex || convexCount <= 0 )
		return nullptr;

	std::vector<RnHull*> hulls;
	RnVector3 center{}, diagonal{};
	float volume = 0;

	for ( int i = 0; i < convexCount; ++i )
	{
		RnHull* hull = Hull( pConvex[i] );
		if ( !hull )
			continue;

		hulls.push_back( hull );
		volume += hull->volume;
		center += hull->centroid * hull->volume;
		RnMat3 shift = rnSteiner( hull->volume, hull->centroid );
		diagonal = diagonal + RnVector3{ hull->inertia[0] + shift.elements[0],
			hull->inertia[4] + shift.elements[4], hull->inertia[8] + shift.elements[8] };
	}

	if ( hulls.empty() )
		return nullptr;

	if ( volume > 0 )
		center /= volume;

	CPhysCollide* model = new CPhysCollide( std::move( hulls ), volume, center );
	if ( convertParams.buildDragAxisAreas )
		model->ComputeOrthographicAreas( convertParams.dragAreaEpsilon );

	if ( volume > 0 )
	{
		RnMat3 shift = rnSteiner( volume, center );
		diagonal -= RnVector3{ shift.elements[0], shift.elements[4], shift.elements[8] };

		model->inertia = diagonal * InchesToMetres * InchesToMetres / volume;
	}

	return model;
}

void CPhysicsCollision::DestroyCollide( CPhysCollide* pCollide )
{
	if ( pCollide && !IsBBoxCache( pCollide ) )
		delete pCollide;
}

int CPhysicsCollision::CollideSize( CPhysCollide* pCollide )
{
	if ( pCollide )
		SerializeRubikon();

	return 0;
}

int CPhysicsCollision::CollideWrite( char* pDest, CPhysCollide* pCollide, bool bSwap )
{
	if ( pCollide )
		SerializeRubikon();

	return 0;
}

CPhysCollide* CPhysicsCollision::UnserializeCollide( char* pBuffer, int size, int index )
{
	CPhysCollide* model = DeserializeRubikon( pBuffer, size );
	if ( model )
		model->index = index;

	return model;
}

float CPhysicsCollision::CollideVolume( CPhysCollide* pCollide )
{
	float volume = 0;

	for ( RnHull* hull : pCollide->hulls )
		volume += hull->volume;

	return volume;
}

float CPhysicsCollision::CollideSurfaceArea( CPhysCollide* pCollide )
{
	return 0.0f;
}

Vector CPhysicsCollision::CollideGetExtent( const CPhysCollide* pCollide, const Vector& collideOrigin, const QAngle& collideAngles, const Vector& direction )
{
	if ( !pCollide )
		return collideOrigin;

	RnTransform frame{ SourceToVrn::Unitless( collideOrigin ), SourceToVrn::Angle( collideAngles ) };
	RnVector3 local = frame.InverseRotate( SourceToVrn::Unitless( direction ) );
	RnVector3 best{};
	float score = -FLT_MAX;
	auto consider = [&]( RnVector3 point )
	{
		float d = local.Dot( point );
		if ( d > score )
		{
			score = d;
			best = point;
		}
	};

	for ( RnHull* hull : pCollide->hulls )
	{
		int i = hull->FindSupportVertex( local );
		if ( i >= 0 )
			consider( hull->vertices.Get()[i] );
	}

	for ( RnBVH* mesh : pCollide->meshes )
	{
		for ( int i = 0; i < mesh->vertexCount; ++i )
		{
			consider( mesh->vertices.Get()[i].position );
		}
	}

	return VrnToSource::Unitless( frame.TransformPoint( best ) );
}

void CPhysicsCollision::CollideGetAABB( Vector* pMins, Vector* pMaxs, const CPhysCollide* pCollide, const Vector& collideOrigin, const QAngle& collideAngles )
{
	RnBounds3 bounds = pCollide ? pCollide->ComputeLocalBounds() : RnBounds3{};
	if ( !pCollide || bounds.mins.Exceeds( bounds.maxs ) )
		bounds = { SourceToVrn::Unitless( collideOrigin ), SourceToVrn::Unitless( collideOrigin ) };
	else
		bounds = RnGeometryMath::TransformBounds( bounds, { SourceToVrn::Unitless( collideOrigin ), SourceToVrn::Angle( collideAngles ) }, 0 );

	if ( pMins )
		*pMins = VrnToSource::Unitless( bounds.mins );

	if ( pMaxs )
		*pMaxs = VrnToSource::Unitless( bounds.maxs );
}

void CPhysicsCollision::CollideGetMassCenter( CPhysCollide* pCollide, Vector* pOutMassCenter )
{
	if ( pOutMassCenter )
		*pOutMassCenter = VrnToSource::Unitless( pCollide->center );
}

void CPhysicsCollision::CollideSetMassCenter( CPhysCollide* pCollide, const Vector& massCenter )
{
	pCollide->center = SourceToVrn::Unitless( massCenter );
}

Vector CPhysicsCollision::CollideGetOrthographicAreas( const CPhysCollide* pCollide )
{
	return VrnToSource::Unitless( pCollide->areas );
}

void CPhysicsCollision::CollideSetOrthographicAreas( CPhysCollide* pCollide, const Vector& areas )
{
	pCollide->areas = SourceToVrn::Unitless( areas );
}

int CPhysicsCollision::CollideIndex( const CPhysCollide* pCollide )
{
	return pCollide ? pCollide->index : 0;
}

CPhysCollide* CPhysicsCollision::BBoxToCollide( const Vector& mins, const Vector& maxs )
{
	if ( mins == maxs )
		return nullptr;

	std::lock_guard<std::mutex> lock( cacheMutex );

	for ( const CPhysicsCollision::CachedBox& box : boxes )
	{
		if ( mins == box.mins && maxs == box.maxs )
			return box.model;
	}

	CPhysConvex* convex = BBoxToConvex( mins, maxs );
	CPhysCollide* model = ConvertConvexToCollide( &convex, 1 );
	if ( model )
		boxes.push_back( { mins, maxs, model } );

	return model;
}

int CPhysicsCollision::GetConvexesUsedInCollideable( const CPhysCollide* pCollideable, CPhysConvex** pOutputArray, int iOutputArrayLimit )
{
	int count = std::min( iOutputArrayLimit, int( pCollideable->hulls.size() ) );

	for ( int i = 0; i < count; ++i )
		pOutputArray[i] = reinterpret_cast<CPhysConvex*>( pCollideable->hulls[i] );

	return count;
}

void CPhysicsCollision::TraceBox( const Vector& start, const Vector& end, const Vector& mins, const Vector& maxs, const CPhysCollide* pCollide, const Vector& collideOrigin, const QAngle& collideAngles, trace_t* ptr )
{
	Ray_t ray;
	ray.Init( start, end, mins, maxs );
	TraceBox( ray, pCollide, collideOrigin, collideAngles, ptr );
}

void CPhysicsCollision::TraceBox( const Ray_t& ray, const CPhysCollide* pCollide, const Vector& collideOrigin, const QAngle& collideAngles, trace_t* ptr )
{
	TraceBox( ray, ~0u, nullptr, pCollide, collideOrigin, collideAngles, ptr );
}

void CPhysicsCollision::TraceBox( const Ray_t& ray, unsigned int contentsMask, IConvexInfo* pConvexInfo, const CPhysCollide* pCollide, const Vector& collideOrigin, const QAngle& collideAngles, trace_t* ptr )
{
	VRnTrace::CastRay( ray, contentsMask, pConvexInfo, pCollide, collideOrigin, collideAngles, ptr );
}

void CPhysicsCollision::TraceCollide( const Vector& start, const Vector& end, const CPhysCollide* pSweepCollide, const QAngle& sweepAngles, const CPhysCollide* pCollide, const Vector& collideOrigin, const QAngle& collideAngles, trace_t* ptr )
{
	VRnTrace::CollideShapeVsShape( start, end, pSweepCollide, sweepAngles,
		pCollide, collideOrigin, collideAngles, ptr );
}

bool CPhysicsCollision::IsBoxIntersectingCone( const Vector& boxAbsMins, const Vector& boxAbsMaxs, const truncatedcone_t& cone )
{
	return TraceBoxAgainstCone( SourceToVrn::Unitless( boxAbsMins ), SourceToVrn::Unitless( boxAbsMaxs ), cone );
}

namespace ivp_compat
{
// Byte-packed because a preceding solid can end on an odd offset.
#pragma pack(push, 1)
struct compactsurfaceheader_t
{
	collideheader_t header;
	int surfaceSize;
	RnVector3 areas;
	int axisMapSize;
};

struct compactsurface_t
{
	RnVector3 center, inertia;
	float radius;
	unsigned flags;
	int rootOffset;
	int reserved[2];
	unsigned id;
};

struct compacttriangle_t
{
	unsigned flags;
	struct Edge
	{
		unsigned short vertex, opposite;
	} edges[3];
	byte Material() const
	{
		return ( flags >> 24 ) & 127;
	}
};

static RnVector3 Convert( RnVector3 p )
{
	return RnVector3{ p.x, p.z, -p.y } * MetresToInches;
}

struct compactledge_t
{
	int pointOffset, gameData;
	unsigned flags;
	short count, reserved;

	const compacttriangle_t& Triangle( int i ) const
	{
		return reinterpret_cast<const compacttriangle_t*>( this + 1 )[i];
	}

	RnVector3 Point( int i ) const
	{
		RnVector3 point;
		memcpy( &point, reinterpret_cast<const char*>( this ) + pointOffset + 16*i, sizeof( point ) );

		return Convert( point );
	}
};
#pragma pack(pop)
}

void CPhysicsCollision::VCollideLoad( vcollide_t* pOutput, int solidCount, const char* pBuffer, int size, bool swap )
{
	*pOutput = {};
	if ( swap )
	{
		Error( "If you got here. Tell me what you did!\n" );
		return;
	}

	if ( solidCount < 0 || solidCount > 32767 || size < 0 )
		return;

	pOutput->solidCount = solidCount;
	pOutput->solids = new CPhysCollide*[solidCount]
	{
	};

	for ( int i = 0; i < solidCount; ++i )
	{
		if ( size < 4 )
		{
			Warning( "Truncated collision data at solid %d. Skipping...\n", i );
			size = 0;
			break;
		}

		int length;
		memcpy( &length, pBuffer, 4 );
		pBuffer += 4;
		size -= 4;
		if ( length < 0 || length > size )
		{
			Warning( "Invalid size %d for solid %d. Skipping...\n", length, i );
			size = 0;
			break;
		}

		const char* data = pBuffer;
		pBuffer += length;
		size -= length;
		if ( length < int( sizeof( collideheader_t ) ) )
		{
			Warning( "Invalid size %d for solid %d. Skipping...\n", length, i );
			continue;
		}

		const collideheader_t* header = reinterpret_cast<const collideheader_t*>( data );
		const ivp_compat::compactsurface_t* surface = nullptr;
		const ivp_compat::compactsurfaceheader_t* poly = nullptr;
		if ( header->id == 0x59485056 ) // VPHY
		{
			if ( header->version != 0x100 && header->version != 0x300 )
				Warning( "Solid with unknown version: 0x%x, may crash!\n", header->version );

			if ( header->type == 0x4e52 )
			{
				CPhysCollide* model = DeserializeRubikon( data, length );
				if ( model )
					model->index = i;
				else
					Warning( "Failed to load COLLIDE_RUBIKON solid %d. Skipping...\n", i );

				pOutput->solids[i] = model;
				continue;
			}

			if ( header->type )
			{
				switch ( header->type )
				{
					case 1: Warning( "Unsupported solid type COLLIDE_MOPP on solid %d. Skipping...\n", i ); break;
					case 2: Warning( "Unsupported solid type COLLIDE_BALL on solid %d. Skipping...\n", i ); break;
					case 3: Warning( "Unsupported solid type COLLIDE_VIRTUAL on solid %d. Skipping...\n", i ); break;
					default: Warning( "Unsupported solid type 0x%x on solid %d. Skipping...\n", header->type, i ); break;
				}

				continue;
			}

			length -= sizeof( ivp_compat::compactsurfaceheader_t );
			if ( length < int( sizeof( ivp_compat::compactsurface_t ) ) )
			{
				Warning( "Failed to load COLLIDE_POLY solid %d. Skipping...\n", i );
				continue;
			}

			poly = ivp_compat::GetSurfaceHeader( header );
			surface = ivp_compat::GetSurface( poly );
		}
		else
		{
			if ( length < int( sizeof( ivp_compat::compactsurface_t ) ) )
			{
				Warning( "Invalid size %d for legacy solid %d. Skipping...\n", length, i );
				continue;
			}

			surface = reinterpret_cast<const ivp_compat::compactsurface_t*>( data );
			if ( surface->id && surface->id != 1397773897 && surface->id != 1230393427 )
			{
				if ( surface->id == 1347440461 )
					Warning( "Unsupported legacy solid type IVP_COMPACT_MOPP_ID on solid %d. Skipping...\n", i );
				else
					Warning( "Unsupported legacy solid type 0x%x on solid %d. Skipping...\n", surface->id, i );

				continue;
			}
		}

		CPhysCollide* model = ivp_compat::DeserializeIVP_Poly( surface, length );
		if ( !model )
		{
			Warning( poly ? "Failed to load COLLIDE_POLY solid %d. Skipping...\n"
				: "Failed to load legacy solid %d. Skipping...\n", i );

			continue;
		}

		if ( poly )
			model->areas = poly->areas;

		RnVector3 inertia = surface->inertia;
		model->inertia = { inertia.x, inertia.z, inertia.y };
		model->index = i;
		pOutput->solids[i] = model;
	}

	pOutput->descSize = size;
	pOutput->pKeyValues = new char[size_t( size ) + 1];
	if ( size )
		memcpy( pOutput->pKeyValues, pBuffer, size );

	pOutput->pKeyValues[size] = 0;
}

void CPhysicsCollision::VCollideUnload( vcollide_t* pVCollide )
{
	for ( int i = 0; i < pVCollide->solidCount; ++i )
		delete pVCollide->solids[i];

	delete[] pVCollide->solids;
	delete[] pVCollide->pKeyValues;
	*pVCollide = {};
}

IVPhysicsKeyParser* CPhysicsCollision::VPhysicsKeyParserCreate( const char* pKeyData )
{
	return CreateVPhysicsKeyParser( pKeyData, false );
}

void CPhysicsCollision::VPhysicsKeyParserDestroy( IVPhysicsKeyParser* pParser )
{
	DestroyVPhysicsKeyParser( pParser );
}

int CPhysicsCollision::CreateDebugMesh( CPhysCollide const* pCollisionModel, Vector** outVerts )
{
	std::vector<Vector> verts;
	auto emit = [&]( RnVector3 a, RnVector3 b, RnVector3 c )
	{
		verts.insert( verts.end(), { VrnToSource::Unitless( a ), VrnToSource::Unitless( c ), VrnToSource::Unitless( b ) } );
	};

	for ( RnHull* hull : pCollisionModel->hulls )
	{
		for ( int i = 0; i < hull->faceCount; ++i )
		{
			Triangulate( *hull, i, emit );
		}
	}

	for ( RnBVH* mesh : pCollisionModel->meshes )
	{
		RnBVH::Vertex* v = mesh->vertices.Get();

		for ( int i = 0; i < mesh->triangleCount; ++i )
		{
			int* t = mesh->triangles.Get()[i].indices;
			emit( v[t[0]].position, v[t[1]].position, v[t[2]].position );
		}
	}

	*outVerts = new Vector[verts.size()];
	std::copy( verts.begin(), verts.end(), *outVerts );
	return verts.size();
}

void CPhysicsCollision::DestroyDebugMesh( int vertCount, Vector* outVerts )
{
	delete[] outVerts;
}

IPhysicsCollision* CPhysicsCollision::ThreadContextCreate()
{
	return this;
}

void CPhysicsCollision::ThreadContextDestroy( IPhysicsCollision* context )
{
}

CPhysCollide* CPhysicsCollision::CreateVirtualMesh( const virtualmeshparams_t& params )
{
	virtualmeshlist_t list{};
	params.pMeshEventHandler->GetVirtualMesh( params.userData, &list );

	if ( list.triangleCount < 0
		|| list.triangleCount > MAX_VIRTUAL_TRIANGLES
		|| list.vertexCount < 0
		|| ( list.vertexCount && !list.pVerts ) )
	{
		return nullptr;
	}

	std::vector<RnVector3> vertices( list.vertexCount );

	for ( int i = 0; i < list.vertexCount; ++i )
		vertices[i] = SourceToVrn::Unitless( list.pVerts[i] );

	std::vector<int> indices;

	for ( int i = 0; i < list.triangleCount; ++i )
	{
		unsigned short* t = list.indices + 3*i;
		indices.insert( indices.end(), { t[0], t[1], t[2], t[2], t[1], t[0] } );
	}

	CPhysCollide* model = new CPhysCollide;
	if ( RnBVH* mesh = rnCreateBVH( list.vertexCount, vertices.data(), list.triangleCount * 2, indices.data() ) )
	{
		model->meshes.push_back( mesh );
	}

	return model;
}

bool CPhysicsCollision::SupportsVirtualMesh()
{
	return true;
}

bool CPhysicsCollision::GetBBoxCacheSize( int* pCachedSize, int* pCachedCount )
{
	std::lock_guard<std::mutex> lock( cacheMutex );
	*pCachedCount = boxes.size();
	*pCachedSize = 0;

	for ( const CPhysicsCollision::CachedBox& box : boxes )
		*pCachedSize += CollideSize( box.model );

	return true;
}

CPolyhedron* CPhysicsCollision::PolyhedronFromConvex( CPhysConvex* const pConvex, bool bUseTempPolyhedron )
{
	RnHull* h = Hull( pConvex );
	if ( !h || h->vertexCount <= 0 || h->edgeCount <= 0 || h->edgeCount > 256 || h->faceCount <= 0 )
	{
		return nullptr;
	}

	CPolyhedron* poly = bUseTempPolyhedron
		? GetTempPolyhedron( h->vertexCount, h->edgeCount/2, h->edgeCount, h->faceCount )
		: CPolyhedron_AllocByNew::Allocate( h->vertexCount, h->edgeCount/2, h->edgeCount, h->faceCount );

	for ( int i = 0; i < h->vertexCount; ++i )
		poly->pVertices[i] = VrnToSource::Unitless( h->vertices.Get()[i] );

	RnHull::HalfEdge* edges = h->edges.Get();
	unsigned short lines[256]{};
	unsigned short line = 0, index = 0;

	for ( int i = 0; i < h->edgeCount; ++i )
	{
		int twin = edges[i].twin;
		if ( twin < i )
			continue;

		lines[i] = lines[twin] = line;
		poly->pLines[line++] = { { edges[i].origin, edges[twin].origin } };
	}

	for ( int i = 0; i < h->faceCount; ++i )
	{
		Polyhedron_IndexedPolygon_t& face = poly->pPolygons[i];
		face.polyNormal = VrnToSource::Unitless( h->planes.Get()[i].normal );
		face.iFirstIndex = index;
		int first = h->faceEdges.Get()[i], e = first;
		do
		{
			Polyhedron_IndexedLineReference_t& ref = poly->pIndices[index++];
			ref.iLineIndex = lines[e];
			ref.iEndPointIndex = e >= edges[e].twin;
			e = edges[e].next;
		} while ( e != first );
		face.iIndexCount = index - face.iFirstIndex;
		std::reverse( poly->pIndices + face.iFirstIndex, poly->pIndices + index );
	}

	return poly;
}

void CPhysicsCollision::OutputDebugInfo( const CPhysCollide* pCollide )
{
}

unsigned int CPhysicsCollision::ReadStat( int statID )
{
	return 0;
}

float CPhysicsCollision::CollideGetRadius( const CPhysCollide* model )
{
	if ( !model )
		return 0;

	float squared = 0;
	auto include = [&]( RnVector3 v )
	{
		RnVector3 delta = v - model->center;
		squared = std::max(squared,delta.LengthSquared());
	};

	for ( RnHull* hull : model->hulls )
	{
		for ( int i = 0; i < hull->vertexCount; ++i )
		{
			include(hull->vertices.Get()[i]);
		}
	}

	for ( RnBVH* mesh : model->meshes )
	{
		for ( int i = 0; i < mesh->vertexCount; ++i )
		{
			include(mesh->vertices.Get()[i].position);
		}
	}

	return std::sqrt(squared);
}

// Public build has no writer.
void SerializeRubikon()
{
	Warning( "SerializeRubikon: I have this implemented... but I don't want to lock in a format yet... Sorry the tools won't work in the public builds yet until I finalize that =)\n" );
}

int ivp_compat::WeldAndShiftVertices( RnVector3* points, int count )
{
	if ( count <= 0 )
		return count;

	RnVector3 center{};

	for ( int i = 0; i < count; ++i )
		center += points[i];

	center /= count;
	RnVector3 lo = points[0] - center, hi = lo;

	for ( int i = 0; i < count; ++i )
	{
		points[i] = points[i] - center;
		lo = lo.Min( points[i] );
		hi = hi.Max( points[i] );
	}

	RnVector3 tolerance = (hi - lo) * 0.05f;

	for ( int i = 0; i < count; ++i )
	{
		for ( int j = count - 1; j > i; --j )
		{
			RnVector3 delta = (points[i] - points[j]).Abs();
			if ( delta.x < tolerance.x && delta.y < tolerance.y && delta.z < tolerance.z )
				points[j] = points[--count];
		}
	}

	for ( int i = 0; i < count; ++i )
		points[i] = points[i] + center;

	return count;
}

bool ivp_compat::IsValidIVPLedge( const char* data, int size, long long offset )
{
	if ( offset < 0 || offset > size - 16LL )
		return false;

	const ivp_compat::compactledge_t* ledge = reinterpret_cast<const ivp_compat::compactledge_t*>( data + offset );
	if ( ledge->count < 0 || offset + 16 + 16 * ledge->count > size )
		return false;

	long long start = offset + ledge->pointOffset;
	if ( start < 0 || start >= size )
		return false;

	for ( int i = 0; i < ledge->count; ++i )
	{
		for ( compacttriangle_t::Edge edge : ledge->Triangle( i ).edges )
		{
			if ( edge.vertex >= ( size - start ) / 16 )
				return false;
		}
	}

	return true;
}

const ivp_compat::compactsurfaceheader_t* ivp_compat::GetSurfaceHeader( const collideheader_t* header )
{
	return reinterpret_cast<const ivp_compat::compactsurfaceheader_t*>( header );
}

const ivp_compat::compactsurface_t* ivp_compat::GetSurface( const ivp_compat::compactsurfaceheader_t* header )
{
	return reinterpret_cast<const ivp_compat::compactsurface_t*>( header + 1 );
}

bool CPhysicsCollision::IsBBoxCache( const CPhysCollide* model )
{
	std::lock_guard<std::mutex> lock( cacheMutex );

	for ( const CPhysicsCollision::CachedBox& box : boxes )
	{
		if ( box.model == model )
			return true;
	}

	return false;
}

IVPhysicsKeyParser* CPhysicsCollision::VPhysicsKeyParserCreate( vcollide_t* data )
{
	return CreateVPhysicsKeyParser( data->pKeyValues, data->isPacked );
}

void* CPhysicsCollision::VCollideAllocUserData( vcollide_t* data, unsigned long bytes )
{
	return nullptr;
}

void CPhysicsCollision::VCollideCheck( vcollide_t* data, const char* name )
{
}

bool CPhysicsCollision::TraceBoxAA( const Ray_t& ray, const CPhysCollide* model, CGameTrace* trace )
{
	TraceBox( ray, model, vec3_origin, vec3_angle, trace );
	return true;
}

VRnShapeMaterials ivp_compat::BuildHullFaceMaterials( const RnHull* hull, const ivp_compat::compactledge_t* ledge )
{
	if ( ledge->count <= 0 )
		return VRnShapeMaterials( {} );

	byte first = ledge->Triangle( 0 ).Material();
	bool uniform = true;

	for ( int i = 1; i < ledge->count; ++i )
		uniform &= ledge->Triangle( i ).Material() == first;

	if ( uniform )
		return VRnShapeMaterials( first ? std::vector<byte>{ first } : std::vector<byte>{} );

	bool hasTriangle = false;
	std::vector<byte> result( hull->faceCount );
	std::vector<float> best( hull->faceCount, -FLT_MAX );
	float extent = std::max( 0.001f, (hull->bounds.maxs - hull->bounds.mins).Length() );

	for ( int i = 0; i < ledge->count; ++i )
	{
		const compacttriangle_t& tri = ledge->Triangle( i );
		RnVector3 a = ledge->Point( tri.edges[0].vertex );
		RnVector3 b = ledge->Point( tri.edges[1].vertex );
		RnVector3 c = ledge->Point( tri.edges[2].vertex );
		RnVector3 center = (a + b + c) / 3;
		RnVector3 n = (b - a).Cross( c - a );
		if ( n.Length() < 1e-6f )
			continue;

		hasTriangle = true;
		n = n.Unit();
		if ( n.Dot( center - hull->centroid ) < 0 )
			n = -n;

		for ( int j = 0; j < hull->faceCount; ++j )
		{
			RnPlane3 plane = hull->planes.Get()[j];
			float score = n.Dot( plane.normal ) - std::fabs( center.Dot( plane.normal ) - plane.distance ) / extent;

			if ( score > best[j] )
			{
				best[j] = score;
				result[j] = tri.Material();
			}
		}
	}

	if ( !hasTriangle )
		result.clear();

	return VRnShapeMaterials( std::move( result ) );
}

RnHull* ivp_compat::IVPLedgeToHull( const ivp_compat::compactledge_t* ledge, VRnShapeMaterials* materials )
{
	materials->indices.clear();
	if ( ledge->count <= 0 )
		return nullptr;

	std::vector<int> indices;

	for ( int i = 0; i < ledge->count; ++i )
	{
		for ( compacttriangle_t::Edge edge : ledge->Triangle( i ).edges )
		{
			indices.push_back( edge.vertex );
		}
	}

	std::sort( indices.begin(), indices.end() );
	indices.erase( std::unique( indices.begin(), indices.end() ), indices.end() );
	std::vector<RnVector3> points;

	for ( int i : indices )
		points.push_back( ledge->Point( i ) );

	int count = ivp_compat::WeldAndShiftVertices( points.data(), points.size() );
	RnHull* hull = count > 3 ? rnCreateHull( count, points.data() ) : nullptr;
	if ( !hull && ledge->count > 1 )
	{
		// Give coplanar ledges thickness along each triangle's reverse normal.
		points.clear();

		for ( int i = 0; i < ledge->count; ++i )
		{
			const compacttriangle_t::Edge* edges = ledge->Triangle( i ).edges;
			RnVector3 a = ledge->Point( edges[0].vertex );
			RnVector3 b = ledge->Point( edges[1].vertex );
			RnVector3 c = ledge->Point( edges[2].vertex );
			RnVector3 shift = (c - a).Cross( b - a ).Unit() * RnGeometryMath::LinearSlop;
			points.insert( points.end(), { a + shift, b + shift, c + shift } );
		}

		hull = rnCreateHull( points.size(), points.data() );
	}

	if ( hull )
	{
		hull->gameData = ledge->gameData;
		*materials = ivp_compat::BuildHullFaceMaterials( hull, ledge );
	}

	return hull;
}

static std::mutex s_DMXMutex;

static RnVector3 FromDmx( const Vector& v )
{
	return { v.x, v.y, v.z };
}

static RnVector3 DmxVector( const CDmxElement& element, const char* key )
{
	return FromDmx( element.GetValue<Vector>( key ) );
}

template<class T>
static std::span<const T> DmxArray( const CDmxElement& element, const char* key )
{
	const CUtlVector<T>& array = element.GetArray<T>( key );
	return { array.Base(), size_t( array.Count() ) };
}

static VRnShapeMaterials ReadDmxMaterials( const CDmxElement& element )
{
	const CUtlBinaryBlock& block = element.GetValue<CUtlBinaryBlock>( "Materials" );
	std::vector<unsigned char> indices;
	if ( block.Length() > 0 )
	{
		const byte* bytes = static_cast<const byte*>( block.Get() );
		indices.assign( bytes, bytes + block.Length() );
	}

	return VRnShapeMaterials( std::move( indices ) );
}

static RnHull* ReadHull( const CDmxElement& e )
{
	std::span<const float> inertia = DmxArray<float>( e, "Inertia" );
	std::span<const int> outgoing = DmxArray<int>( e, "VertexEdges" );
	std::span<const Vector> points = DmxArray<Vector>( e, "Positions" );
	std::span<const int> edges = DmxArray<int>( e, "Edges" );
	std::span<const int> faces = DmxArray<int>( e, "FaceEdges" );
	std::span<const Vector> normals = DmxArray<Vector>( e, "PlaneNormals" );
	std::span<const float> offsets = DmxArray<float>( e, "PlaneOffsets" );

	if ( inertia.size() != 9
		|| points.size() < 4
		|| points.size() > 256
		|| points.size() != outgoing.size()
		|| edges.size() < 48
		|| edges.size() > 1024
		|| edges.size() % 8
		|| faces.size() < 4
		|| faces.size() > 256
		|| faces.size() != normals.size()
		|| faces.size() != offsets.size() )
	{
		return nullptr;
	}

	size_t count = edges.size()/4;

	for ( unsigned i : outgoing )
	{
		if ( i >= count )
			return nullptr;
	}

	for ( unsigned i : faces )
	{
		if ( i >= count )
			return nullptr;
	}

	for ( size_t i = 0; i < edges.size(); i += 4 )
	{
		if ( unsigned( edges[i] ) >= count
			|| unsigned( edges[i+1] ) >= count
			|| unsigned( edges[i+2] ) >= points.size()
			|| unsigned( edges[i+3] ) >= faces.size() )
		{
			return nullptr;
		}
	}

	// Serialized twins need only be reciprocal. They need not be adjacent.
	for ( size_t i = 0; i < count; ++i )
	{
		size_t twin = edges[4*i + 1];
		if ( twin == i || edges[4*twin + 1] != int( i ) )
			return nullptr;
	}

	for ( size_t i = 0; i < outgoing.size(); ++i )
	{
		if ( edges[4*outgoing[i] + 2] != int( i ) )
			return nullptr;
	}

	for ( size_t i = 0; i < faces.size(); ++i )
	{
		int edge = faces[i];
		size_t visited = 0;
		do
		{
			if ( edges[4*edge + 3] != int( i ) || ++visited > count )
				return nullptr;

			edge = edges[4*edge];
		}
		while ( edge != faces[i] );
	}

	RnHull* h = rnAllocateHull( points.size(), count, faces.size() );
	if ( !h )
		return nullptr;

	h->bounds = { DmxVector( e, "BoundsMin" ), DmxVector( e, "BoundsMax" ) };
	h->centroid = DmxVector( e, "Center" );
	h->volume = e.GetValue<float>( "Mass" );
	h->gameData = e.GetValue<int>( "GameData" );
	std::copy( inertia.begin(), inertia.end(), h->inertia );
	std::copy( outgoing.begin(), outgoing.end(), h->vertexEdges.Get() );
	std::copy( faces.begin(), faces.end(), h->faceEdges.Get() );

	for ( size_t i = 0; i < points.size(); ++i )
		h->vertices.Get()[i] = FromDmx( points[i] );

	for ( size_t i = 0; i < count; ++i )
	{
		const int* p = edges.data() + i*4;
		h->edges.Get()[i] = { byte(p[0]), byte(p[1]), byte(p[2]), byte(p[3]) };
	}

	for ( size_t i = 0; i < faces.size(); ++i )
		h->planes.Get()[i] = { FromDmx( normals[i] ), offsets[i] };

	return h;
}

static RnBVH* ReadMesh( const CDmxElement& e )
{
	std::span<const Vector> lo = DmxArray<Vector>( e, "NodeBoundsMin" );
	std::span<const Vector> hi = DmxArray<Vector>( e, "NodeBoundsMax" );
	std::span<const int> data = DmxArray<int>( e, "NodeData" );
	std::span<const int> first = DmxArray<int>( e, "NodeTriangleOffsets" );
	std::span<const Vector> vertices = DmxArray<Vector>( e, "Vertices" );
	std::span<const int> triangles = DmxArray<int>( e, "Triangles" );

	if ( data.empty()
		|| lo.size() != data.size()
		|| hi.size() != data.size()
		|| first.size() != data.size()
		|| vertices.size() < 3
		|| triangles.empty()
		|| triangles.size() % 3 )
	{
		return nullptr;
	}

	for ( unsigned vertex : triangles )
	{
		if ( vertex >= vertices.size() )
			return nullptr;
	}

	// The file validator checks the complete tree, including unreachable
	// nodes and repeated children, before allocating the runtime BVH.
	struct Visit
	{
		size_t index;
		int depth;
	};
	std::vector<Visit> stack{ { 0, 1 } };
	std::vector<bool> seen( data.size() );
	size_t visited = 0;
	while ( !stack.empty() )
	{
		auto [index, depth] = stack.back();
		stack.pop_back();
		if ( depth > 64 || seen[index] )
			return nullptr;

		seen[index] = true;
		++visited;

		unsigned node = data[index];
		size_t value = node >> 2;
		if ( ( node & 3 ) == 3 )
		{
			if ( unsigned( first[index] ) + value > triangles.size()/3 )
				return nullptr;
		}
		else
		{
			if ( value < 2 || index + value >= data.size() )
				return nullptr;

			stack.push_back( { index + value, depth + 1 } );
			stack.push_back( { index + 1, depth + 1 } );
		}
	}

	if ( visited != data.size() )
		return nullptr;

	RnBVH* m = rnAllocateBVH( data.size(), vertices.size(), triangles.size()/3 );
	if ( !m )
		return nullptr;

	m->bounds = { DmxVector( e, "BoundsMin" ), DmxVector( e, "BoundsMax" ) };

	for ( size_t i = 0; i < data.size(); ++i )
		m->nodes.Get()[i] = { FromDmx( lo[i] ), unsigned( data[i] ), FromDmx( hi[i] ), unsigned( first[i] ) };

	for ( size_t i = 0; i < vertices.size(); ++i )
		m->vertices.Get()[i].position = FromDmx( vertices[i] );

	memcpy( m->triangles.Get(), triangles.data(), triangles.size_bytes() );
	return m;
}

CPhysCollide* DeserializeRubikon( const void* buffer, int size )
{
	if ( !buffer || size <= int( sizeof( collideheader_t ) ) )
		return nullptr;

	const collideheader_t* header = static_cast<const collideheader_t*>( buffer );
	if ( header->version != 0x300 )
	{
		Warning( "Unknown COLLIDE_RUBIKON version 0x%x, recompile the model/map.\n", header->version );
		return nullptr;
	}

	std::lock_guard<std::mutex> lock( s_DMXMutex );
	DECLARE_DMX_CONTEXT_NODECOMMIT();

	const uint8_t* bytes = static_cast<const uint8_t*>( buffer );
	CUtlBuffer dmx( bytes + sizeof( *header ), size - int( sizeof( *header ) ), CUtlBuffer::READ_ONLY );
	CDmxElement* root = nullptr;
	bool read = UnserializeDMX( dmx, &root );
	auto cleanup = []( CDmxElement* element ) { CleanupDMX( element ); };
	std::unique_ptr<CDmxElement, decltype( cleanup )> document( root, cleanup );
	if ( !read || !root )
	{
		Warning( "Failed to read COLLIDE_RUBIKON DMX.\n" );
		return nullptr;
	}

	int version = root->GetValue<int>( "Version" );
	if ( V_strcmp( root->GetTypeString(), "VRnCollide" ) || version != 1 )
	{
		Warning( "Unknown COLLIDE_RUBIKON DMX (%s version %d), recompile the model/map.\n",
			root->GetTypeString(), version );

		return nullptr;
	}

	std::span<CDmxElement* const> hulls = DmxArray<CDmxElement*>( *root, "Hulls" );
	std::span<CDmxElement* const> meshes = DmxArray<CDmxElement*>( *root, "BVHs" );
	if ( hulls.empty() && meshes.empty() )
		return nullptr;

	if ( !hulls.empty() && !meshes.empty() )
	{
		Warning( "COLLIDE_RUBIKON with both hulls and BVHs isn't supported.\n" );
		return nullptr;
	}

	std::unique_ptr<CPhysCollide> model = std::make_unique<CPhysCollide>();
	std::vector<VRnShapeMaterials> materials;
	bool hasMaterials = false;

	for ( CDmxElement* e : hulls )
	{
		RnHull* h = e ? ReadHull( *e ) : nullptr;
		if ( !h )
		{
			Warning( "Invalid shape in COLLIDE_RUBIKON, recompile the model/map.\n" );
			return nullptr;
		}

		model->hulls.push_back( h );
		hasMaterials |= e->HasAttribute( "Materials" );
		materials.push_back( ReadDmxMaterials( *e ) );
	}

	for ( CDmxElement* e : meshes )
	{
		RnBVH* m = e ? ReadMesh( *e ) : nullptr;
		if ( !m )
		{
			Warning( "Invalid shape in COLLIDE_RUBIKON, recompile the model/map.\n" );
			return nullptr;
		}

		model->meshes.push_back( m );
		hasMaterials |= e->HasAttribute( "Materials" );
		materials.push_back( ReadDmxMaterials( *e ) );
	}

	if ( hasMaterials )
	{
		if ( hulls.empty() )
			model->SetBVHMaterials( std::move( materials ) );
		else
			model->SetHullMaterials( std::move( materials ) );
	}

	model->volume = root->GetValue<float>( "Mass" );
	model->center = DmxVector( *root, "MassCenter" );
	model->inertia = DmxVector( *root, "RotInertia" );
	model->areas = DmxVector( *root, "OrthoAreas" );
	return model.release();
}

void CPhysicsCollision::DuplicateAndScale( vcollide_t* out, const vcollide_t* in, float scale )
{
	*out = {};
	out->solidCount = in->solidCount;
	out->solids = new CPhysCollide*[out->solidCount]
	{
	};

	for ( int i = 0; i < in->solidCount; ++i )
	{
		CPhysCollide* src = in->solids[i];
		if ( !src )
			continue;

		CPhysCollide* dst = out->solids[i] = new CPhysCollide;

		for ( RnHull* hull : src->hulls )
		{
			RnHull* copy = rnCloneHull( hull );
			copy->Scale( scale );
			dst->hulls.push_back( copy );
		}

		for ( RnBVH* mesh : src->meshes )
		{
			RnBVH* copy = rnCloneBVH( mesh );
			copy->Scale( { scale, scale, scale } );
			dst->meshes.push_back( copy );
		}

		dst->volume = src->volume * scale * scale * scale;
		dst->center = src->center * scale;
		dst->inertia = src->inertia * (scale * scale);
		dst->areas = src->areas;
		dst->index = src->index;
		dst->hullMaterials = src->hullMaterials;
		dst->meshMaterials = src->meshMaterials;
	}

	out->isPacked = in->isPacked;
	out->descSize = in->descSize;
	out->pKeyValues = new char[in->descSize + 1]{};
	if ( in->descSize )
		memcpy( out->pKeyValues, in->pKeyValues, in->descSize );
}

bool ivp_compat::GetAllIVPLedges( const char* data, int size, long long offset, int depth, CUtlVector<const ivp_compat::compactledge_t*>& ledges )
{
	if ( offset < 0 || offset > size - 28LL || depth > 1024 )
		return false;

	int right, leaf;
	memcpy( &right, data + offset, 4 );
	memcpy( &leaf, data + offset + 4, 4 );
	if ( right < 0 )
		return false;

	if ( right )
	{
		return ivp_compat::GetAllIVPLedges( data, size, offset + right, depth + 1, ledges ) &&
			ivp_compat::GetAllIVPLedges( data, size, offset + 28, depth + 1, ledges );
	}

	if ( !ivp_compat::IsValidIVPLedge( data, size, offset + leaf ) )
		return false;

	ledges.AddToTail( reinterpret_cast<const ivp_compat::compactledge_t*>( data + offset + leaf ) );
	return true;
}

CPhysCollide* ivp_compat::DeserializeIVP_Poly( const ivp_compat::compactsurface_t* surface, int size )
{
	if ( size < 48 )
		return nullptr;

	CUtlVector<const ivp_compat::compactledge_t*> ledges;
	if ( !ivp_compat::GetAllIVPLedges( reinterpret_cast<const char*>( surface ), size, surface->rootOffset, 0, ledges ) )
	{
		return nullptr;
	}

	std::unique_ptr<CPhysCollide> model = std::make_unique<CPhysCollide>();

	for ( int i = 0; i < ledges.Count(); ++i )
	{
		VRnShapeMaterials materials( std::vector<byte>{} );
		RnHull* hull = ivp_compat::IVPLedgeToHull( ledges[i], &materials );
		if ( !hull )
			continue;

		model->hulls.push_back( hull );
		model->hullMaterials.push_back( std::move( materials ) );
		model->volume += hull->volume;
		model->center += hull->centroid * hull->volume;
	}

	if ( model->hulls.empty() )
		return nullptr;

	if ( std::none_of( model->hullMaterials.begin(), model->hullMaterials.end(),
		[]( const VRnShapeMaterials& m )
		{
			return !m.indices.empty();
		} ) )
	{
		model->hullMaterials.clear();
	}

	if ( model->volume > 0 )
		model->center /= model->volume;

	RnVector3 center = ivp_compat::Convert( surface->center );
	if ( (center - model->center).Abs().Exceeds( { 0.001f, 0.001f, 0.001f } ) )
		model->center = center;

	return model.release();
}

CPhysicsCollision::~CPhysicsCollision()
{
	for ( CPhysicsCollision::CachedBox& box : boxes )
		delete box.model;
}
