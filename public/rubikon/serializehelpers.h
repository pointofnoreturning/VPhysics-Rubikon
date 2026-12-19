//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#pragma once

#include <cstdint>

// Displacements are measured from the offset field itself, including after a clone.
template <class T>
struct RnRelativeOffset
{
	T* Get()
	{
		return bytes
			? reinterpret_cast<T*>( reinterpret_cast<std::uintptr_t>( this ) + bytes )
			: nullptr;
	}

	const T* Get() const
	{
		return bytes
			? reinterpret_cast<const T*>( reinterpret_cast<std::uintptr_t>( this ) + bytes )
			: nullptr;
	}

	std::int32_t bytes;
};
