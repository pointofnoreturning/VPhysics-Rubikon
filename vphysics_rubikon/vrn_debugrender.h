//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#pragma once

#include <mutex>
#include <unordered_map>
#include "tier1/strtools.h"
#include "tier1/refcount.h"
#include "tier1/smartptr.h"
#include "tier1/utlvector.h"
#include "rubikon/event.h"

class IMesh;
class IVDebugOverlay;

class VRnDebugMeshSet final : public CRefCounted1<IRefCounted, CRefCountServiceMT>
{
public:
	~VRnDebugMeshSet() override;
	CUtlVector<IMesh*> meshes;
};

class VRnPhysicsDebugRenderer
{
public:
	VRnPhysicsDebugRenderer();
	~VRnPhysicsDebugRenderer();

	static VRnPhysicsDebugRenderer& GetInstance();
	void OnShapeRemoved( RnBody*, RnShape* shape );
	IVDebugOverlay* GetDebugOverlay();
	void Shutdown();
	CSmartPtr<VRnDebugMeshSet> CreateDebugMesh( const RnBody* body, const RnShape* shape );
	void RenderPhysicsSystem( RnWorld& world );

private:
	std::mutex mutex;
	std::unordered_map<const RnShape*, CSmartPtr<VRnDebugMeshSet>> cache;
	bool shutdown = false;
	bool warned = false;
};
