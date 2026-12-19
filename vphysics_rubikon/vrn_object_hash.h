//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#pragma once

#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include "vphysics_interface.h"
#include "vphysics/object_hash.h"

class CPhysicsObjectPairHash final : public IPhysicsObjectPairHash
{
public:
	CPhysicsObjectPairHash();
	~CPhysicsObjectPairHash() override;

	void	AddObjectPair( void* pObject0, void* pObject1 ) override;
	void	RemoveObjectPair( void* pObject0, void* pObject1 ) override;
	bool	IsObjectPairInHash( void* pObject0, void* pObject1 ) override;
	void	RemoveAllPairsForObject( void* pObject0 ) override;
	bool	IsObjectInHash( void* pObject0 ) override;

	int		GetPairCountForObject( void* pObject0 ) override;
	int		GetPairListForObject( void* pObject0, int nMaxCount, void** ppObjectList ) override;

private:
	using Pair = std::pair<void*, void*>;
	struct VRnObjectPairHasher
	{
		std::size_t operator()( const Pair& pair ) const;
	};

	static Pair MakePair( void* a, void* b );
	void EraseObjectNeighbour( void* object, void* neighbour );

	std::unordered_set<Pair, VRnObjectPairHasher> m_pairs;
	std::unordered_map<void*, std::vector<void*>> m_neighbours;
};
