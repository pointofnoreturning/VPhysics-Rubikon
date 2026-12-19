//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#pragma once

#include <mutex>
#include "tier1/strtools.h"
#include "vphysics_interface.h"
#include "vrn_physcollide.h"
#include "tier1/utlvector.h"

// Common prefix of VPHY solids. The preceding solid can end on an odd byte.
#pragma pack(push, 1)
struct collideheader_t
{
	unsigned id;
	unsigned short version, type;
};
#pragma pack(pop)

namespace ivp_compat
{
	struct compactsurfaceheader_t;
	struct compactledge_t;
	struct compactsurface_t;
}

class CPhysicsCollision final : public IPhysicsCollision
{
public:
	~CPhysicsCollision() override;

	CPhysConvex*	ConvexFromVerts( Vector** pVerts, int vertCount ) override;
	CPhysConvex*	ConvexFromPlanes( float* pPlanes, int planeCount, float mergeDistance ) override;
	float			ConvexVolume( CPhysConvex* pConvex ) override;
	float			ConvexSurfaceArea( CPhysConvex* pConvex ) override;
	void			SetConvexGameData( CPhysConvex* pConvex, unsigned int gameData ) override;
	void			ConvexFree( CPhysConvex* pConvex ) override;
	CPhysConvex*	BBoxToConvex( const Vector& mins, const Vector& maxs ) override;
	CPhysConvex*	ConvexFromConvexPolyhedron( const CPolyhedron& ConvexPolyhedron ) override;
	void			ConvexesFromConvexPolygon( const Vector& vPolyNormal, const Vector* pPoints, int iPointCount, CPhysConvex** pOutput ) override;

	CPhysPolysoup*	PolysoupCreate() override;
	void			PolysoupDestroy( CPhysPolysoup* pSoup ) override;
	void			PolysoupAddTriangle( CPhysPolysoup* pSoup, const Vector& a, const Vector& b, const Vector& c, int materialIndex7bits ) override;
	CPhysCollide*	ConvertPolysoupToCollide( CPhysPolysoup* pSoup, bool useMOPP ) override;

	CPhysCollide*	ConvertConvexToCollide( CPhysConvex** pConvex, int convexCount ) override;
	CPhysCollide*	ConvertConvexToCollideParams( CPhysConvex** pConvex, int convexCount, const convertconvexparams_t& convertParams ) override;
	void			DestroyCollide( CPhysCollide* pCollide ) override;

	int				CollideSize( CPhysCollide* pCollide ) override;
	int				CollideWrite( char* pDest, CPhysCollide* pCollide, bool bSwap ) override;
	CPhysCollide*	UnserializeCollide( char* pBuffer, int size, int index ) override;

	float			CollideVolume( CPhysCollide* pCollide ) override;
	float			CollideSurfaceArea( CPhysCollide* pCollide ) override;

	Vector			CollideGetExtent( const CPhysCollide* pCollide, const Vector& collideOrigin, const QAngle& collideAngles, const Vector& direction ) override;
	void			CollideGetAABB( Vector* pMins, Vector* pMaxs, const CPhysCollide* pCollide, const Vector& collideOrigin, const QAngle& collideAngles ) override;

	void			CollideGetMassCenter( CPhysCollide* pCollide, Vector* pOutMassCenter ) override;
	void			CollideSetMassCenter( CPhysCollide* pCollide, const Vector& massCenter ) override;

	Vector			CollideGetOrthographicAreas( const CPhysCollide* pCollide ) override;
	void			CollideSetOrthographicAreas( CPhysCollide* pCollide, const Vector& areas ) override;

	int				CollideIndex( const CPhysCollide* pCollide ) override;

	CPhysCollide*	BBoxToCollide( const Vector& mins, const Vector& maxs ) override;
	int				GetConvexesUsedInCollideable( const CPhysCollide* pCollideable, CPhysConvex** pOutputArray, int iOutputArrayLimit ) override;

	void			TraceBox( const Vector& start, const Vector& end, const Vector& mins, const Vector& maxs, const CPhysCollide* pCollide, const Vector& collideOrigin, const QAngle& collideAngles, trace_t* ptr ) override;
	void			TraceBox( const Ray_t& ray, const CPhysCollide* pCollide, const Vector& collideOrigin, const QAngle& collideAngles, trace_t* ptr ) override;
	void			TraceBox( const Ray_t& ray, unsigned int contentsMask, IConvexInfo* pConvexInfo, const CPhysCollide* pCollide, const Vector& collideOrigin, const QAngle& collideAngles, trace_t* ptr ) override;

	void			TraceCollide( const Vector& start, const Vector& end, const CPhysCollide* pSweepCollide, const QAngle& sweepAngles, const CPhysCollide* pCollide, const Vector& collideOrigin, const QAngle& collideAngles, trace_t* ptr ) override;

	bool			IsBoxIntersectingCone( const Vector& boxAbsMins, const Vector& boxAbsMaxs, const truncatedcone_t& cone ) override;

	void			VCollideLoad( vcollide_t* pOutput, int solidCount, const char* pBuffer, int size, bool swap ) override;
	void			VCollideUnload( vcollide_t* pVCollide ) override;

	IVPhysicsKeyParser*	VPhysicsKeyParserCreate( const char* pKeyData ) override;
	void			VPhysicsKeyParserDestroy( IVPhysicsKeyParser* pParser ) override;

	int				CreateDebugMesh( CPhysCollide const* pCollisionModel, Vector** outVerts ) override;
	void			DestroyDebugMesh( int vertCount, Vector* outVerts ) override;

	ICollisionQuery*	CreateQueryModel( CPhysCollide* pCollide ) override;
	void			DestroyQueryModel( ICollisionQuery* pQuery ) override;

	IPhysicsCollision*	ThreadContextCreate() override;
	void			ThreadContextDestroy( IPhysicsCollision* context ) override;

	CPhysCollide*	CreateVirtualMesh( const virtualmeshparams_t& params ) override;
	bool			SupportsVirtualMesh() override;

	bool			GetBBoxCacheSize( int* pCachedSize, int* pCachedCount ) override;

	CPolyhedron*	PolyhedronFromConvex( CPhysConvex* const pConvex, bool bUseTempPolyhedron ) override;

	void			OutputDebugInfo( const CPhysCollide* pCollide ) override;
	unsigned int	ReadStat( int statID ) override;

	float CollideGetRadius( const CPhysCollide* model ) override;
	bool IsBBoxCache( const CPhysCollide* model );
	IVPhysicsKeyParser* VPhysicsKeyParserCreate( vcollide_t* data );
	void* VCollideAllocUserData( vcollide_t* data, unsigned long bytes );
	void VCollideCheck( vcollide_t* data, const char* name );
	bool TraceBoxAA( const Ray_t& ray, const CPhysCollide* model, CGameTrace* trace );
	void DuplicateAndScale( vcollide_t* out, const vcollide_t* in, float scale ) override;

private:
	struct CachedBox
	{
		Vector mins, maxs;
		CPhysCollide* model;
	};

	std::mutex cacheMutex;
	std::vector<CachedBox> boxes;
};

namespace ivp_compat
{
	int WeldAndShiftVertices( RnVector3* points, int count );
	bool IsValidIVPLedge( const char* data, int size, long long offset );
	const ivp_compat::compactsurfaceheader_t* GetSurfaceHeader( const collideheader_t* header );
	const ivp_compat::compactsurface_t* GetSurface( const ivp_compat::compactsurfaceheader_t* header );
	VRnShapeMaterials BuildHullFaceMaterials( const RnHull* hull, const ivp_compat::compactledge_t* ledge );
	RnHull* IVPLedgeToHull( const ivp_compat::compactledge_t* ledge, VRnShapeMaterials* materials );
	bool GetAllIVPLedges( const char* data, int size, long long offset, int depth, CUtlVector<const ivp_compat::compactledge_t*>& ledges );
	CPhysCollide* DeserializeIVP_Poly( const ivp_compat::compactsurface_t* surface, int size );
}

void SerializeRubikon();
CPhysCollide* DeserializeRubikon( const void* buffer, int size );
