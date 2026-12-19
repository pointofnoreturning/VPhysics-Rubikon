//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#pragma once

#include <unordered_map>
#include "vrn_collision_set.h"
#include "tier1/tier1.h"

namespace tf { class Executor; }

class IVDebugOverlay;

class CPhysics final : public CTier1AppSystem<IPhysics>
{
public:
	~CPhysics();

	// IAppSystem
	bool						Connect( CreateInterfaceFn factory ) override;
	void*						QueryInterface( const char* pInterfaceName ) override;
	InitReturnVal_t				Init() override;
	void						Shutdown() override;

	// IPhysics
	IPhysicsEnvironment*		CreateEnvironment() override;
	void						DestroyEnvironment( IPhysicsEnvironment* pEnvironment ) override;
	IPhysicsEnvironment*		GetActiveEnvironmentByIndex( int index ) override;

	IPhysicsObjectPairHash*		CreateObjectPairHash() override;
	void						DestroyObjectPairHash( IPhysicsObjectPairHash* pHash ) override;

	IPhysicsCollisionSet*		FindOrCreateCollisionSet( unsigned int id, int maxElementCount ) override;
	IPhysicsCollisionSet*		FindCollisionSet( unsigned int id ) override;
	void						DestroyAllCollisionSets() override;

	tf::Executor* GetExecutor() const
	{
		return m_executor;
	}

	IVDebugOverlay* GetDebugOverlay() const
	{
		return m_debugOverlay;
	}

	void SetDebugOverlay( IVDebugOverlay* overlay )
	{
		m_debugOverlay = overlay;
	}

private:
	tf::Executor* m_executor = nullptr;
	std::unordered_map<unsigned int, CPhysicsCollisionSet> m_collisionSets;
	IVDebugOverlay* m_debugOverlay = nullptr;
};

extern CPhysics s_Physics;
