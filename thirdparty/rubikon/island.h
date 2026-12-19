//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#pragma once

#include "rubikon/graphedge.h"
#include <cstddef>

struct RnWorldSample;

class RnIsland
{
public:
	RnIsland();
	RnIsland( const RnIsland& ) = delete;
	RnIsland& operator=( const RnIsland& ) = delete;

	struct Pair
	{
		int a, b;
	};
	enum Stage { Forces, Load, Velocity, Save, Integrate, Position, Proxies, Sleep, StageCount };

	// Allocate once per constructed island. Free merges the timings into the world.
	void Allocate( int nb, RnBody** bodyList, int nj, RnJoint** jointList, int nc, RnContact** contactList );
	void Free( RnWorldSample& sample );
	void Solve( float dt, int velocityIterations, int positionIterations, const RnVector3& gravity, bool allowSleep );

	void MoveProxies();

	int bodyCount = 0;
	RnBody** bodies = nullptr;
	RnVector3* velocities = nullptr; // linear, angular for each body
	int jointCount = 0;
	RnJoint** joints = nullptr;
	Pair* jointIndices = nullptr;
	unsigned char* jointBuffer = nullptr;
	int contactCount = 0;
	RnContact** contacts = nullptr;
	Pair* contactIndices = nullptr;
	unsigned char* contactBuffer = nullptr;
	bool asleep = false;
	float milliseconds[StageCount] = {};
};
