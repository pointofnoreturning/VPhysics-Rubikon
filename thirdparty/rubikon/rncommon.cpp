//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#include "rubikon/rncommon.h"
#include <cctype>
#include <cstdlib>

#ifdef _WIN32
#include <malloc.h>
#endif

char* rnStrIStrNonEmpty( char* text, const char* needle )
{
	for ( ; *text; ++text )
	{
		char* a = text;
		const char* b = needle;

		while ( *a && *b && std::tolower( static_cast<unsigned char>( *a ) ) ==
		                     std::tolower( static_cast<unsigned char>( *b ) ) )
		{
			++a;
			++b;
		}

		if ( !*b )
			return text;
	}

	return nullptr;
}

void* rnAlloc( unsigned long bytes )
{
	return std::malloc( bytes );
}

void* rnRealloc( void* memory, unsigned long bytes )
{
	return std::realloc( memory, bytes );
}

void rnFree( void* memory )
{
	std::free( memory );
}

void* rnAlignedAlloc( unsigned long bytes, unsigned long alignment )
{
#ifdef _WIN32
	return _aligned_malloc( bytes, alignment );
#else
	return std::aligned_alloc( alignment, ( bytes + alignment - 1 ) & ~( alignment - 1 ) );
#endif
}

void rnAlignedFree( void* memory )
{
#ifdef _WIN32
	_aligned_free( memory );
#else
	std::free( memory );
#endif
}

char* rnStrIStr( char* text, char const* needle )
{
	return *needle ? rnStrIStrNonEmpty( text, needle ) : text;
}

const char* rnStrIStr( char const* text, char const* needle )
{
	return rnStrIStr( const_cast<char*>( text ), needle );
}
