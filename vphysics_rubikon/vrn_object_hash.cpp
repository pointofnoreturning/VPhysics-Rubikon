//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#include "vrn_object_hash.h"

#include <algorithm>
#include <cstdint>

CPhysicsObjectPairHash::CPhysicsObjectPairHash()
{
	m_pairs.reserve( 2048 );
	m_neighbours.reserve( 2048 );
}

CPhysicsObjectPairHash::~CPhysicsObjectPairHash() = default;

CPhysicsObjectPairHash::Pair CPhysicsObjectPairHash::MakePair( void* a, void* b )
{
	if ( std::less<void*>{}( b, a ) )
		std::swap( a, b );

	return { a, b };
}

std::size_t CPhysicsObjectPairHash::VRnObjectPairHasher::operator()( const Pair& pair ) const
{
	const std::uintptr_t a = ( reinterpret_cast<std::uintptr_t>( pair.first ) >> 3 ) + 0x9e3779b9u;
	const std::uintptr_t b = ( reinterpret_cast<std::uintptr_t>( pair.second ) >> 3 ) + 0x9e3779b9u;

	return a ^ ( b + ( a << 6 ) + ( a >> 2 ) );
}

void CPhysicsObjectPairHash::AddObjectPair( void* a, void* b )
{
	if ( !m_pairs.insert( MakePair( a, b ) ).second )
		return;

	// Both endpoints contribute an entry even when they are the same object.
	m_neighbours[a].push_back( b );
	m_neighbours[b].push_back( a );
}

void CPhysicsObjectPairHash::EraseObjectNeighbour( void* object, void* neighbour )
{
	auto it = m_neighbours.find( object );
	if ( it == m_neighbours.end() )
		return;

	std::vector<void*>& list = it->second;
	auto found = std::find( list.begin(), list.end(), neighbour );
	if ( found != list.end() )
	{
		*found = list.back();
		list.pop_back();
	}

	if ( list.empty() )
		m_neighbours.erase( it );
}

void CPhysicsObjectPairHash::RemoveObjectPair( void* a, void* b )
{
	if ( !m_pairs.erase( MakePair( a, b ) ) )
		return;

	EraseObjectNeighbour( a, b );
	EraseObjectNeighbour( b, a );
}

bool CPhysicsObjectPairHash::IsObjectPairInHash( void* a, void* b )
{
	return m_pairs.find( MakePair( a, b ) ) != m_pairs.end();
}

void CPhysicsObjectPairHash::RemoveAllPairsForObject( void* object )
{
	auto it = m_neighbours.find( object );
	if ( it == m_neighbours.end() )
		return;

	std::vector<void*> list = std::move( it->second );
	m_neighbours.erase( it );

	for ( void* neighbour : list )
	{
		m_pairs.erase( MakePair( object, neighbour ) );
		EraseObjectNeighbour( neighbour, object );
	}
}

bool CPhysicsObjectPairHash::IsObjectInHash( void* object )
{
	return m_neighbours.find( object ) != m_neighbours.end();
}

int CPhysicsObjectPairHash::GetPairCountForObject( void* object )
{
	auto it = m_neighbours.find( object );
	return it == m_neighbours.end() ? 0 : static_cast<int>( it->second.size() );
}

int CPhysicsObjectPairHash::GetPairListForObject( void* object, int maxCount, void** output )
{
	if ( !output || maxCount <= 0 )
		return 0;

	auto it = m_neighbours.find( object );
	if ( it == m_neighbours.end() )
		return 0;

	const int count = std::min( maxCount, static_cast<int>( it->second.size() ) );
	std::copy_n( it->second.begin(), count, output );
	return count;
}
