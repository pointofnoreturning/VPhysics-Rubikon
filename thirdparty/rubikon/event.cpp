//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#include "rubikon/event.h"

// Static storage supplies the zeroed array headers and destroys the signals
// in reverse declaration order.
namespace RnEvent
{
	RnSignal<void (RnWorld*, RnBody*)> BodyAdded, BodyRemoved;
	RnSignal<void (RnWorld*, RnJoint*)> JointAdded, JointRemoved;
	RnSignal<void (RnWorld*, RnContact*)> TouchBegin, TouchEnd;
	RnSignal<void (RnBody*, RnShape*)> ShapeAdded, ShapeRemoved;
}

template class RnSignal<void (RnWorld*, RnBody*)>;
template class RnSignal<void (RnWorld*, RnJoint*)>;
template class RnSignal<void (RnWorld*, RnContact*)>;
template class RnSignal<void (RnBody*, RnShape*)>;
