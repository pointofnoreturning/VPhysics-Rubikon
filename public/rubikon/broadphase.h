//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#pragma once

#include "dynamictree.h"
#include "proxy.h"

namespace tf { class Executor; }

struct RnProxyPair
{
	bool operator==( const RnProxyPair& other ) const
	{
		return first == other.first && second == other.second;
	}

	bool operator<( const RnProxyPair& other ) const
	{
		return first == other.first ? second < other.second : first < other.first;
	}

	RnProxy first, second;
};

class RnBroadphase
{
public:
	RnBroadphase( tf::Executor* executor, RnWorld* owner );

	RnProxy CreateProxy( const RnBounds3& bounds, RnShape* shape );
	void MoveProxy( RnProxy proxy, const RnBounds3& bounds );
	void TouchProxy( RnProxy proxy );
	int GetProxyCount() const;
	void BufferMove( RnProxy proxy );
	void UnbufferMove( RnProxy proxy );
	RnShape* DestroyProxy( RnProxy proxy );
	RnShape* GetShape( RnProxy proxy ) const;

	// BuildNewContacts specialization. The caller owns the output array.
	void Update( RnArray<RnProxyPair>& pairs );

	tf::Executor* executor;
	RnWorld* world;
	RnDynamicTree trees[3];
	RnArray<RnProxy> moves;
};
