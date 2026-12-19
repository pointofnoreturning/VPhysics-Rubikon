//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#pragma once

void* rnAlloc( unsigned long bytes );
void* rnRealloc( void* memory, unsigned long bytes );
void rnFree( void* memory );

void* rnAlignedAlloc( unsigned long bytes, unsigned long alignment );
void rnAlignedFree( void* memory );

char* rnStrIStrNonEmpty( char* text, const char* needle );
char* rnStrIStr( char* text, char const* needle );
const char* rnStrIStr( char const* text, char const* needle );
