//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#pragma once

unsigned long long rnGetTicks();
unsigned long long rnGetTicksPerSecond();
float rnTicksToSeconds( unsigned long long ticks );
float rnTicksToMilliSeconds( unsigned long long ticks );
