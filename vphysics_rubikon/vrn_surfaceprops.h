//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#pragma once

#include "tier1/strtools.h"
#include "vphysics_interface.h"
#include "tier1/utlsymbol.h"
#include "tier1/utlvector.h"
#include "isaverestore.h"

class CPhysicsSurfaceProps;

class IVRnMaterial
{
public:
	virtual ~IVRnMaterial() = default;
	virtual float GetFrictionFactor() = 0;
	virtual float Unused_GetSecondFrictionFactor() = 0;
	virtual float GetElasticity() = 0;
	virtual float GetDamping() = 0;
	virtual float Unused_GetAdhesion() = 0;
	virtual const char* GetName() = 0;
};

class VRnMaterial final : public IVRnMaterial
{
public:
	~VRnMaterial() override;
	float GetFrictionFactor() override;
	float Unused_GetSecondFrictionFactor() override;
	float GetElasticity() override;
	float GetDamping() override;
	float Unused_GetAdhesion() override;
	const char* GetName() override;

	CUtlSymbol name;
	surfacedata_t data{};
};

class VRnMaterialManager
{
public:
	explicit VRnMaterialManager( CPhysicsSurfaceProps* props );

	void SetPropMap( int* map, int count );
	int RemapIVPMaterialIndex( int index ) const;

	static constexpr int MaxMaterials = 128;

private:
	CPhysicsSurfaceProps* m_props;
	unsigned short m_map[MaxMaterials];
};

class VRnMaterialIndexOps final : public CDefSaveRestoreOps
{
public:
	bool IsEmpty( const SaveRestoreFieldInfo_t& field ) override;
	void MakeEmpty( const SaveRestoreFieldInfo_t& field ) override;
	void Restore( const SaveRestoreFieldInfo_t& field, IRestore* restore ) override;
	void Save( const SaveRestoreFieldInfo_t& field, ISave* save ) override;
};

class IPhysicsSurfacePropsInternal : public IPhysicsSurfaceProps
{
public:
	virtual IVRnMaterial* GetIVPMaterial( int index ) = 0;
	virtual int GetIVPMaterialIndex( const IVRnMaterial* material ) const = 0;
	virtual VRnMaterialManager* GetIVPManager() = 0;
	virtual int RemapIVPMaterialIndex( int index ) const = 0;
	virtual const char* GetReservedMaterialName( int index ) const = 0;
};

class CPhysicsSurfaceProps final : public IPhysicsSurfacePropsInternal
{
public:
	CPhysicsSurfaceProps();
	~CPhysicsSurfaceProps() override;

	int				ParseSurfaceData( const char* pFilename, const char* pTextfile ) override;
	int				SurfacePropCount() const override;

	int				GetSurfaceIndex( const char* pSurfacePropName ) const override;
	void			GetPhysicsProperties( int surfaceDataIndex, float* density, float* thickness, float* friction, float* elasticity ) const override;

	surfacedata_t*	GetSurfaceData( int surfaceDataIndex ) override;
	const char*		GetString( unsigned short stringTableIndex ) const override;

	const char*		GetPropName( int surfaceDataIndex ) const override;

	void			SetWorldMaterialIndexTable( int* pMapArray, int mapSize ) override;

	void			GetPhysicsParameters( int surfaceDataIndex, surfacephysicsparams_t* pParamsOut ) const override;
	IVRnMaterial* GetIVPMaterial( int index ) override;
	int GetIVPMaterialIndex( const IVRnMaterial* material ) const override;
	VRnMaterialManager* GetIVPManager() override;
	int RemapIVPMaterialIndex( int index ) const override;
	const char* GetReservedMaterialName( int index ) const override;
	const IVRnMaterial* GetIVPMaterial( int index ) const;
	ISaveRestoreOps* GetMaterialIndexDataOps() const;

private:
	VRnMaterial* GetInternalSurface( int index );
	const VRnMaterial* GetInternalSurface( int index ) const;
	bool IsReservedMaterialIndex( int index ) const;
	int GetReservedSurfaceIndex( const char* name ) const;
	int GetReservedFallBack( int index ) const;
	void CopyPhysicsProperties( VRnMaterial* material, int index );
	bool AddFileToDatabase( const char* filename );
	int ParseSurfaceBlocks( const char* text );
	void ApplyProperty( VRnMaterial& material, const char* key, const char* value );

	CUtlSymbolTableMT m_symbols;
	CUtlVector<VRnMaterial> m_materials;
	CUtlVector<CUtlSymbol> m_files;
	VRnMaterialManager m_manager;
	bool m_hasShadow = false;
	int m_shadowIndex = 0;
};

extern CPhysicsSurfaceProps s_SurfaceProps;
