//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#pragma once

// Low two bits select the body-type tree. The remaining bits index its pool.
struct RnProxy
{
	int Tree() const
	{
		return value & 3;
	}
	int Leaf() const
	{
		return value >> 2;
	}
	bool Valid() const
	{
		return value != 3;
	}
	bool operator==( RnProxy other ) const
	{
		return value == other.value;
	}
	bool operator<( RnProxy other ) const
	{
		return Tree() != other.Tree() ? Tree() < other.Tree() : Leaf() < other.Leaf();
	}

	unsigned int value = 3;
};
