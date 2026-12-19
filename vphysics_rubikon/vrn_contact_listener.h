//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#pragma once

#include "rubikon/world.h"
#include "vphysics_interface.h"
#include <atomic>
#include <mutex>
#include <unordered_map>
#include <vector>

class CPhysicsObject;
class RnContact;
struct RnManifold;

class VRnPhysicsContactListener final : public IRnSource1Callbacks
{
public:
	using Pair = std::pair<CPhysicsObject*,CPhysicsObject*>;
	struct PairHash
	{
		size_t operator()( Pair pair ) const
		{
			size_t a = (size_t(pair.first)>>3) + 0x9e3779b9;
			size_t b = (size_t(pair.second)>>3) + 0x9e3779b9;
			return a ^ (b + (a<<6) + (a>>2));
		}
	};

	struct VRnPhysicsCollisionInfo
	{
		VRnPhysicsCollisionInfo( CPhysicsObject*, CPhysicsObject*, const RnContact&, const RnManifold&, float );
		explicit VRnPhysicsCollisionInfo( Pair pair );
		Pair objects;
		RnVector3 normal{}, point{}, speed{}, relativeVelocity{};
		float collisionSpeed = 0, energy = 0;
		int surfaces[2];
		RnVector3 linear[2]{}, angular[2]{}, postLinear[2]{}, postAngular[2]{};
		float approach = 0;
		bool captured = false;
	};
	struct VRnPhysicsCollisionData final : IPhysicsCollisionData
	{
		VRnPhysicsCollisionInfo info;
		VRnPhysicsCollisionData( VRnPhysicsCollisionInfo value )
			: info(value)
		{
		}
		void GetSurfaceNormal( Vector& out ) override;
		void GetContactPoint( Vector& out ) override;
		void GetContactSpeed( Vector& out ) override;
	};
	struct VRnPhysicsCollisionEvent
	{
		vcollisionevent_t event{};
		VRnPhysicsCollisionData data;
	};
	template<class T> struct VRnPhysicsEventTracker
	{
		std::atomic<unsigned long long> mask{};
		std::vector<T> queues[64];
		void Push( T value );
		template<class F> void Drain( F visitor );
	};

	explicit VRnPhysicsContactListener( RnWorld* owner )
		: world(owner)
	{
	}
	bool RemoveTouchCount( CPhysicsObject*, CPhysicsObject* );
	void RemoveTouchCounts( CPhysicsObject* );
	void CaptureVelocities();
	void FlushCallbacks();
	void ProcessFriction( float dt );
	void OnStartTouch( RnContact* ) override;
	void OnEndTouch( RnContact* ) override;
	bool ShouldCollide( RnBody*, RnBody* ) override;
	void Touch( RnContact*, bool start );

	RnWorld* world;
	IPhysicsCollisionEvent* events = nullptr;
	IPhysicsCollisionSolver* solver = nullptr;
	float timestep = 1.f/60;
	bool deferred = false, flushing = false;
	std::recursive_mutex solverMutex;
	std::mutex touchMutex;
	std::unordered_map<Pair,int,PairHash> touchCounts;
	std::atomic<unsigned> collisionCount{};
	std::unordered_map<Pair,VRnPhysicsCollisionEvent*,PairHash> strongest;
	VRnPhysicsEventTracker<VRnPhysicsCollisionEvent> collisions;
	VRnPhysicsEventTracker<VRnPhysicsCollisionData> starts, friction, ends;
	VRnPhysicsEventTracker<Pair> enters, leaves, fluidStarts, fluidEnds;
};
