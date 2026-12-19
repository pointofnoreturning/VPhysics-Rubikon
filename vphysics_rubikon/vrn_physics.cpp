//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#include <taskflow/taskflow.hpp>
#include "tier1/strtools.h"
#include "vrn_physics.h"
#include "materialsystem/imaterialsystem.h"
#include "tier2/tier2.h"
#include "vrn_debugrender.h"
#include "vrn_trace_visualizer.h"

#include "vrn_environment.h"
#include "vrn_object_hash.h"

static ConVar vrn_is_rubikon( "vrn_is_rubikon", "1", 0 );
static ConVar vrn_max_threads( "vrn_max_threads", "8", 0 );

CPhysics s_Physics;

EXPOSE_SINGLE_INTERFACE_GLOBALVAR( CPhysics, IPhysics, VPHYSICS_INTERFACE_VERSION, s_Physics );

CPhysics::~CPhysics() = default;

bool CPhysics::Connect( CreateInterfaceFn factory )
{
	if ( !CTier1AppSystem<IPhysics>::Connect( factory ) )
		return false;

	g_pMaterialSystem = static_cast<IMaterialSystem*>( factory( MATERIAL_SYSTEM_INTERFACE_VERSION, nullptr ) );

	return true;
}

void* CPhysics::QueryInterface( const char* pInterfaceName )
{
	CreateInterfaceFn factory = Sys_GetFactoryThis();
	return factory( pInterfaceName, nullptr );
}

InitReturnVal_t CPhysics::Init()
{
	InitReturnVal_t result = CTier1AppSystem<IPhysics>::Init();
	if ( result != INIT_OK )
		return result;

	MathLib_Init( 2.2f, 2.2f, 0.0f, 2 );
	int workers = std::thread::hardware_concurrency() / 2;
	workers = std::max( 1, std::min( workers, vrn_max_threads.GetInt() ) );
	m_executor = new tf::Executor( workers );
	VRnPhysicsDebugRenderer::GetInstance();
	return INIT_OK;
}

void CPhysics::Shutdown()
{
	VRnPhysicsDebugRenderer::GetInstance().Shutdown();
	VRnTraceVisualizer::Shutdown();
	delete m_executor;
	m_executor = nullptr;
	CTier1AppSystem<IPhysics>::Shutdown();
}

IPhysicsEnvironment* CPhysics::CreateEnvironment()
{
	return new CPhysicsEnvironment( m_executor );
}

void CPhysics::DestroyEnvironment( IPhysicsEnvironment* pEnvironment )
{
	delete static_cast<CPhysicsEnvironment*>( pEnvironment );
}

IPhysicsEnvironment* CPhysics::GetActiveEnvironmentByIndex( int index )
{
	return nullptr;
}

IPhysicsObjectPairHash* CPhysics::CreateObjectPairHash()
{
	return new CPhysicsObjectPairHash;
}

void CPhysics::DestroyObjectPairHash( IPhysicsObjectPairHash* pHash )
{
	delete static_cast<CPhysicsObjectPairHash*>( pHash );
}

IPhysicsCollisionSet* CPhysics::FindOrCreateCollisionSet( unsigned int id, int maxElementCount )
{
	if ( maxElementCount > CPhysicsCollisionSet::MaxElements )
		return nullptr;

	return &m_collisionSets[id];
}

IPhysicsCollisionSet* CPhysics::FindCollisionSet( unsigned int id )
{
	auto it = m_collisionSets.find( id );
	return it == m_collisionSets.end() ? nullptr : &it->second;
}

void CPhysics::DestroyAllCollisionSets()
{
	m_collisionSets.clear();
}
