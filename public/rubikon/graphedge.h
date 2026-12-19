//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#pragma once

#include "rnmath.h"

class RnBody;
class RnShape;
class RnJoint;
class RnContact;
class RnWorld;

// The sentinel and an unlinked node point to themselves.
template <class T>
class RnListNode
{
public:
	virtual ~RnListNode();

	RnListNode* prev = this;
	RnListNode* next = this;
};

template <> RnListNode<RnShape>::~RnListNode();
template <> RnListNode<RnBody>::~RnListNode();
template <> RnListNode<RnContact>::~RnListNode();
template <> RnListNode<RnJoint>::~RnListNode();

struct RnContactEdge
{
	RnBody* other;
	RnContact* contact;
	RnContactEdge* prev;
	RnContactEdge* next;
};

struct RnJointEdge
{
	RnBody* other;
	RnJoint* joint;
	RnJointEdge* prev;
	RnJointEdge* next;
};
