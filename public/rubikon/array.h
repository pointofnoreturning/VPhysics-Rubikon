//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#pragma once

#include "rncommon.h"
#include <algorithm>
#include <climits>
#include <initializer_list>
#include <memory>
#include <utility>
#include <type_traits>

// The header is also the base of RnStackArray. Only the buffer immediately
// following the header is borrowed.
template<class T>
class RnArray
{
public:
	RnArray() = default;
	explicit RnArray( int n )
		: RnArray()
	{
		resize( n );
	}
	RnArray( int n, const T& value )
		: RnArray()
	{
		assign( n, value );
	}
	RnArray( std::initializer_list<T> values )
		: RnArray()
	{
		assign( values.begin(), values.end() );
	}
	RnArray( const RnArray& src )
		: RnArray()
	{
		assign( src.first, src.last );
	}
	RnArray( RnArray&& src )
		: RnArray()
	{
		Take( src );
	}
	~RnArray()
	{
		Release();
	}

private:
	bool Inline() const
	{
		return static_cast<const void*>( first ) == this + 1;
	}

	void Release()
	{
		clear();

		if ( !Inline() )
			rnAlignedFree( first );

		first = last = capacityEnd = nullptr;
	}

	void Take( RnArray& src )
	{
		if ( src.Inline() )
		{
			Reserve( src.Count() );
			last = std::uninitialized_move( src.first, src.last, first );
			src.clear();
		}
		else
		{
			first = std::exchange( src.first, nullptr );
			last = std::exchange( src.last, nullptr );
			capacityEnd = std::exchange( src.capacityEnd, nullptr );
		}
	}

	void Grow()
	{
		int n = Count();
		if ( n > INT_MAX / 2 )
			throw std::bad_array_new_length();

		Reserve( n ? 2*n : 1 );
	}

protected:
	static T* Allocate( int capacity )
	{
		static_assert( alignof(T) <= 16 );

		T* data = static_cast<T*>( rnAlignedAlloc( sizeof(T)*capacity, 16 ) );
		if ( !data )
			throw std::bad_alloc();

		return data;
	}

public:
	RnArray& operator=( RnArray src )
	{
		Release();
		Take( src );
		return *this;
	}

	int Count() const
	{
		return first ? int( last - first ) : 0;
	}
	size_t size() const
	{
		return Count();
	}
	bool empty() const
	{
		return first == last;
	}
	T* data()
	{
		return first;
	}
	const T* data() const
	{
		return first;
	}
	T* begin()
	{
		return first;
	}
	const T* begin() const
	{
		return first;
	}
	T* end()
	{
		return last;
	}
	const T* end() const
	{
		return last;
	}
	T& operator[]( size_t i )
	{
		return first[i];
	}
	const T& operator[]( size_t i ) const
	{
		return first[i];
	}
	T& back()
	{
		return last[-1];
	}
	const T& back() const
	{
		return last[-1];
	}
	T& front()
	{
		return *first;
	}
	const T& front() const
	{
		return *first;
	}
	void pop_back()
	{
		std::destroy_at( --last );
	}
	void clear()
	{
		std::destroy( first, last );
		last = first;
	}

	void Reserve( int capacity )
	{
		if ( capacity <= 0 || ( first && capacity <= capacityEnd - first ) )
			return;

		T* data = Allocate( capacity );
		int count = Count();

		if ( count )
		{
			std::unique_ptr<T, decltype(&rnAlignedFree)> guard( data, rnAlignedFree );
			if constexpr ( std::is_nothrow_move_constructible_v<T> )
				std::uninitialized_move( first, last, data );
			else
				std::uninitialized_copy( first, last, data );

			guard.release();
		}

		Release();
		first = data;
		last = data + count;
		capacityEnd = data + capacity;
	}

	void resize( int n )
	{
		n = std::max( n, 0 );
		Reserve( n );

		if ( n < Count() )
			std::destroy( first + n, last );
		else if ( n > Count() )
			std::uninitialized_value_construct_n( last, n - Count() );

		last = n ? first + n : first;
	}

	void resize( int n, T value )
	{
		if ( n <= Count() )
		{
			resize( n );
		}
		else
		{
			Reserve( n );
			last = std::uninitialized_fill_n( last, n - Count(), value );
		}
	}

	// Copy before reallocating when the argument belongs to this array.
	int PushBack( const T& value )
	{
		int index = Count();

		if ( last == capacityEnd )
		{
			T copy( value );
			Grow();
			std::construct_at( last, std::move( copy ) );
		}
		else
		{
			std::construct_at( last, value );
		}

		++last;
		return index;
	}

	template<class... Args>
	T& emplace_back( Args&&... args )
	{
		if ( last == capacityEnd )
			Grow();

		std::construct_at( last, std::forward<Args>( args )... );
		return *last++;
	}

	void Append( const T* from, const T* to )
	{
		for ( ; from != to; ++from )
			PushBack( *from );
	}

	void Append( std::initializer_list<T> values )
	{
		Append( values.begin(), values.end() );
	}
	void assign( const T* from, const T* to )
	{
		clear();

		if ( from != to )
		{
			Reserve( int( to - from ) );
			last = std::uninitialized_copy( from, to, first );
		}
	}

	void assign( int n, const T& value )
	{
		clear();
		Reserve( n );
		last = std::uninitialized_fill_n( first, n, value );
	}

	bool operator==( const RnArray& other ) const
	{
		return Count() == other.Count() && std::equal( first, last, other.first );
	}

	T *first = nullptr, *last = nullptr, *capacityEnd = nullptr;
};

template<class T, int N>
class RnStackArray : public RnArray<T>
{
	static_assert( N > 0 && alignof(T) <= alignof(void*) );
public:
	explicit RnStackArray( int count = 0 )
	{
		count = std::max( 0, count );
		this->first = this->last = count <= N
			? reinterpret_cast<T*>( storage )
			: this->Allocate( count );
		this->capacityEnd = this->first + std::max( N, count );
		this->last = std::uninitialized_value_construct_n( this->first, count );
	}

	RnStackArray( const RnStackArray& ) = delete;
	RnStackArray& operator=( const RnStackArray& ) = delete;

private:
	alignas(T) unsigned char storage[sizeof(T)*N];
};
