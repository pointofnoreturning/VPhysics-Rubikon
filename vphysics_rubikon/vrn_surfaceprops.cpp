//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#include "vrn_surfaceprops.h"
#include "vrn_keyparser.h"

#include <cstdint>
#include <cstdlib>

static constexpr int ShadowIndex = 0xf000;
static constexpr char ShadowName[] = "$MATERIAL_INDEX_SHADOW";

CPhysicsSurfaceProps s_SurfaceProps;
static VRnMaterialIndexOps s_materialIndexOps;

EXPOSE_SINGLE_INTERFACE_GLOBALVAR( CPhysicsSurfaceProps, IPhysicsSurfaceProps, VPHYSICS_SURFACEPROPS_INTERFACE_VERSION, s_SurfaceProps );

CPhysicsSurfaceProps::CPhysicsSurfaceProps()
	: m_symbols( 0, 32, true )
	, m_files( 8, 8 )
	, m_manager( this )
{
	m_symbols.AddString( "" );
	m_materials.EnsureCapacity( VRnMaterialManager::MaxMaterials );
	VRnMaterial& surface = m_materials[m_materials.AddToTail()];
	surface.name = m_symbols.AddString( "default" );
	surface.data.physics = { 0.8f, 0.25f, 2000.0f, 0.0f, 0.0f };
}

CPhysicsSurfaceProps::~CPhysicsSurfaceProps() = default;

bool CPhysicsSurfaceProps::AddFileToDatabase( const char* filename )
{
	const CUtlSymbol file = m_symbols.AddString( filename );
	if ( m_files.HasElement( file ) )
		return false;

	m_files.AddToTail( file );
	return true;
}

int CPhysicsSurfaceProps::ParseSurfaceData( const char* filename, const char* text )
{
	return AddFileToDatabase( filename ) ? ParseSurfaceBlocks( text ) : 0;
}

int CPhysicsSurfaceProps::ParseSurfaceBlocks( const char* text )
{
	char key[1024], value[1024];

	while ( text )
	{
		text = ParseKeyvalue( text, key, value );
		if ( V_strcmp( value, "{" ) )
			continue;

		VRnMaterial material;
		material.name = m_symbols.AddString( key );
		const int index = GetSurfaceIndex( key );
		CopyPhysicsProperties( &material, index < 0 ? 0 : index );

		while ( text )
		{
			text = ParseKeyvalue( text, key, value );
			if ( !V_strcmp( key, "}" ) )
			{
				if ( index < 0 )
					m_materials.AddToTail( material );
				else if ( VRnMaterial* existing = GetInternalSurface( index ) )
					existing->data = material.data;

				break;
			}

			ApplyProperty( material, key, value );
		}
	}

	if ( !m_hasShadow )
	{
		m_hasShadow = true;
		VRnMaterial shadow;
		shadow.name = m_symbols.AddString( ShadowName );
		CopyPhysicsProperties( &shadow, 0 );
		shadow.data.physics.friction = 0.8f;
		shadow.data.physics.elasticity = 0.001f;
		m_shadowIndex = m_materials.AddToTail( shadow );
	}

	if ( GetSurfaceIndex( "default" ) != 0 )
		Warning( "Physics materials broken!\n" );

	return SurfacePropCount();
}

void CPhysicsSurfaceProps::ApplyProperty( VRnMaterial& material, const char* key, const char* value )
{
	surfacedata_t& data = material.data;
	if ( !V_strcmp( key, "base" ) )
	{
		const int index = GetSurfaceIndex( value );
		if ( index < 0 )
		{
			DevWarning( "You define specify the base material %s before it can be used in %s.\n", value, m_symbols.String( material.name ) );
		}
		else
		{
			CopyPhysicsProperties( &material, index );
		}

		return;
	}

	struct FloatProperty
	{
		const char* key;
		float* field;
	};
	const FloatProperty numbers[] = {
		{ "thickness", &data.physics.thickness },
		{ "density", &data.physics.density },
		{ "elasticity", &data.physics.elasticity },
		{ "friction", &data.physics.friction },
		{ "dampening", &data.physics.dampening },
		{ "maxspeedfactor", &data.game.maxSpeedFactor },
		{ "jumpfactor", &data.game.jumpFactor },
		{ "audioReflectivity", &data.audio.reflectivity },
		{ "audioHardnessFactor", &data.audio.hardnessFactor },
		{ "audioHardMinVelocity", &data.audio.hardVelocityThreshold },
		{ "audioRoughnessFactor", &data.audio.roughnessFactor },
		{ "scrapeRoughThreshold", &data.audio.roughThreshold },
		{ "impactHardThreshold", &data.audio.hardThreshold },
	};

	for ( const FloatProperty& property : numbers )
	{
		if ( !V_stricmp( key, property.key ) )
		{
			*property.field = static_cast<float>( std::strtod( value, nullptr ) );
			return;
		}
	}

	struct SoundProperty
	{
		const char* key;
		unsigned short surfacesoundnames_t::*field;
	};
	static constexpr SoundProperty sounds[] = {
		{ "stepleft", &surfacesoundnames_t::stepleft },
		{ "stepright", &surfacesoundnames_t::stepright },
		{ "impactsoft", &surfacesoundnames_t::impactSoft },
		{ "impacthard", &surfacesoundnames_t::impactHard },
		{ "scrapesmooth", &surfacesoundnames_t::scrapeSmooth },
		{ "scraperough", &surfacesoundnames_t::scrapeRough },
		{ "bulletimpact", &surfacesoundnames_t::bulletImpact },
		{ "break", &surfacesoundnames_t::breakSound },
		{ "strain", &surfacesoundnames_t::strainSound },
		{ "rolling", &surfacesoundnames_t::rolling },
	};

	for ( const SoundProperty& sound : sounds )
	{
		if ( !V_strcmp( key, sound.key ) )
		{
			data.sounds.*sound.field = m_symbols.AddString( value );
			return;
		}
	}

	if ( !V_strcmp( key, "climbable" ) )
	{
		data.game.climbable = static_cast<unsigned char>( std::atoi( value ) );
	}
	else if ( !V_strcmp( key, "gamematerial" ) )
	{
		const char c = value[0];
		if ( c && !value[1] && ( c < '0' || c > '9' ) )
			data.game.material = c >= 'a' && c <= 'z' ? c - 'a' + 'A' : c;
		else
			data.game.material = static_cast<unsigned short>( std::atoi( value ) );
	}
}

int CPhysicsSurfaceProps::SurfacePropCount() const
{
	return m_materials.Count();
}

int CPhysicsSurfaceProps::GetSurfaceIndex( const char* name ) const
{
	if ( *name == '$' )
	{
		const int reserved = GetReservedSurfaceIndex( name );
		if ( reserved >= 0 )
			return reserved;
	}

	const CUtlSymbol symbol = m_symbols.Find( name );
	if ( symbol.IsValid() )
	{
		for ( int i = 0; i < SurfacePropCount(); ++i )
		{
			if ( m_materials[i].name == symbol )
				return i;
		}
	}

	return -1;
}

const char* CPhysicsSurfaceProps::GetReservedMaterialName( int index ) const
{
	return index == ShadowIndex ? ShadowName : nullptr;
}

bool CPhysicsSurfaceProps::IsReservedMaterialIndex( int index ) const
{
	return index >= VRnMaterialManager::MaxMaterials;
}

int CPhysicsSurfaceProps::GetReservedSurfaceIndex( const char* name ) const
{
	return !V_stricmp( name, ShadowName ) ? ShadowIndex : -1;
}

int CPhysicsSurfaceProps::GetReservedFallBack( int index ) const
{
	return index == ShadowIndex ? m_shadowIndex : 0;
}

VRnMaterial* CPhysicsSurfaceProps::GetInternalSurface( int index )
{
	return const_cast<VRnMaterial*>( static_cast<const CPhysicsSurfaceProps*>( this )->GetInternalSurface( index ) );
}

const VRnMaterial* CPhysicsSurfaceProps::GetInternalSurface( int index ) const
{
	if ( IsReservedMaterialIndex( index ) )
		index = GetReservedFallBack( index );

	return m_materials.IsValidIndex( index ) ? &m_materials[index] : nullptr;
}

void CPhysicsSurfaceProps::CopyPhysicsProperties( VRnMaterial* material, int index )
{
	if ( const VRnMaterial* source = GetInternalSurface( index ) )
		material->data = source->data;
}

IVRnMaterial* CPhysicsSurfaceProps::GetIVPMaterial( int index )
{
	return GetInternalSurface( index );
}

const IVRnMaterial* CPhysicsSurfaceProps::GetIVPMaterial( int index ) const
{
	return GetInternalSurface( index );
}

int CPhysicsSurfaceProps::GetIVPMaterialIndex( const IVRnMaterial* material ) const
{
	// Check the byte offset before converting a potentially foreign pointer to an index.
	const std::uintptr_t offset = reinterpret_cast<std::uintptr_t>( material ) -
		reinterpret_cast<std::uintptr_t>( m_materials.Base() );

	if ( offset >= SurfacePropCount() * sizeof( VRnMaterial ) || offset % sizeof( VRnMaterial ) )
		return -1;

	return static_cast<int>( offset / sizeof( VRnMaterial ) );
}

surfacedata_t* CPhysicsSurfaceProps::GetSurfaceData( int index )
{
	VRnMaterial* surface = GetInternalSurface( index );
	return surface ? &surface->data : &m_materials[0].data;
}

void CPhysicsSurfaceProps::GetPhysicsProperties( int index, float* density, float* thickness, float* friction, float* elasticity ) const
{
	const VRnMaterial* surface = GetInternalSurface( index );
	const surfacephysicsparams_t& physics = ( surface ? surface : &m_materials[0] )->data.physics;
	if ( friction )
		*friction = physics.friction;

	if ( elasticity )
		*elasticity = physics.elasticity;

	if ( density )
		*density = physics.density;

	if ( thickness )
		*thickness = physics.thickness;
}

void CPhysicsSurfaceProps::GetPhysicsParameters( int index, surfacephysicsparams_t* out ) const
{
	if ( const VRnMaterial* surface = GetInternalSurface( index ); surface && out )
		*out = surface->data.physics;
}

const char* CPhysicsSurfaceProps::GetString( unsigned short index ) const
{
	return m_symbols.String( CUtlSymbol( index ) );
}

const char* CPhysicsSurfaceProps::GetPropName( int index ) const
{
	const VRnMaterial* surface = GetInternalSurface( index );
	return surface ? m_symbols.String( surface->name ) : nullptr;
}

VRnMaterialManager::VRnMaterialManager( CPhysicsSurfaceProps* props )
	: m_props( props )
{
	for ( int i = 0; i < MaxMaterials; ++i )
		m_map[i] = i;
}

void VRnMaterialManager::SetPropMap( int* map, int count )
{
	for ( int i = 0; i < count && i < MaxMaterials; ++i )
		m_map[i] = static_cast<unsigned short>( map[i] );
}

int VRnMaterialManager::RemapIVPMaterialIndex( int index ) const
{
	return index >= 0 && index < MaxMaterials ? m_map[index] : index;
}

void CPhysicsSurfaceProps::SetWorldMaterialIndexTable( int* map, int count )
{
	m_manager.SetPropMap( map, count );
}

int CPhysicsSurfaceProps::RemapIVPMaterialIndex( int index ) const
{
	return m_manager.RemapIVPMaterialIndex( index );
}

VRnMaterialManager* CPhysicsSurfaceProps::GetIVPManager()
{
	return nullptr;
}

ISaveRestoreOps* CPhysicsSurfaceProps::GetMaterialIndexDataOps() const
{
	return &s_materialIndexOps;
}

bool VRnMaterialIndexOps::IsEmpty( const SaveRestoreFieldInfo_t& field )
{
	return *static_cast<int*>( field.pField ) == 0;
}

void VRnMaterialIndexOps::MakeEmpty( const SaveRestoreFieldInfo_t& field )
{
	*static_cast<int*>( field.pField ) = 0;
}

void VRnMaterialIndexOps::Restore( const SaveRestoreFieldInfo_t& field, IRestore* restore )
{
	char name[1024] = {};
	restore->ReadString( name, sizeof( name ), restore->ReadInt() );
	const int index = s_SurfaceProps.GetSurfaceIndex( name );
	*static_cast<int*>( field.pField ) = index < 0 ? 0 : index;
}

void VRnMaterialIndexOps::Save( const SaveRestoreFieldInfo_t& field, ISave* save )
{
	const char* name = s_SurfaceProps.GetPropName( *static_cast<int*>( field.pField ) );
	if ( !name )
		name = s_SurfaceProps.GetPropName( 0 );

	const int length = V_strlen( name ) + 1;
	save->WriteInt( &length );
	save->WriteString( name );
}

float VRnMaterial::GetFrictionFactor()
{
	return data.physics.friction;
}

float VRnMaterial::Unused_GetSecondFrictionFactor()
{
	return 0.0f;
}

float VRnMaterial::GetElasticity()
{
	return data.physics.elasticity;
}

float VRnMaterial::GetDamping()
{
	return data.physics.dampening;
}

float VRnMaterial::Unused_GetAdhesion()
{
	return 0.0f;
}

VRnMaterial::~VRnMaterial() = default;

const char* VRnMaterial::GetName()
{
	return s_SurfaceProps.GetString( name );
}
