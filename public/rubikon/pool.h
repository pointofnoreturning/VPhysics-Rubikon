//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#pragma once

#include "rncommon.h"
#include <climits>
#include <cstddef>
#include <cstring>
#include <new>
#include <type_traits>

template<class T>
class RnPool
{
	static_assert( alignof(T) <= 16 && std::is_trivially_copyable_v<T> && offsetof(T, nextFree) == 0 );
public:
	RnPool() = default;
	~RnPool();
	RnPool( const RnPool& ) = delete;
	RnPool& operator=( const RnPool& ) = delete;

	int Alloc();
	void Free( int index );

	int capacity = 0;
	T* nodes = nullptr;
	int freeList = -1;
};

template<class T>
RnPool<T>::~RnPool()
{
	rnAlignedFree( nodes );
}

template<class T>
void RnPool<T>::Free( int index )
{
	nodes[index].nextFree = freeList;
	freeList = index;
}

template<class T>
int RnPool<T>::Alloc()
{
	if ( freeList < 0 )
	{
		if ( capacity > INT_MAX / 2 )
			throw std::bad_array_new_length();

		int count = capacity ? 2 * capacity : 2;
		T* data = static_cast<T*>( rnAlignedAlloc( sizeof(T)*count, 16 ) );
		if ( !data )
			throw std::bad_alloc();

		for ( int i = 0; i < count; ++i )
			new (data + i) T;

		if ( capacity )
			std::memcpy( data, nodes, sizeof(T)*capacity );

		rnAlignedFree( nodes );
		nodes = data;

		for ( int i = capacity; i < count; ++i )
			nodes[i].nextFree = i + 1;

		nodes[count-1].nextFree = -1;
		freeList = capacity;
		capacity = count;
	}

	int index = freeList;
	freeList = nodes[index].nextFree;
	return index;
}
