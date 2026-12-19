//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#pragma once

#include "array.h"
#include "graphedge.h"
template<class Signature> class RnDelegate;

template<class A, class B>
class RnDelegate<void (A*, B*)>
{
public:
	template<class T, void (T::*Method)( A*, B* )>
	static void MethodProxy( void* receiver, A* a, B* b )
	{
		( static_cast<T*>( receiver )->*Method )( a, b );
	}

	template<class T, void (T::*Method)( A*, B* )>
	static RnDelegate Bind( T* receiver )
	{
		return { receiver, &MethodProxy<T, Method> };
	}

	void* object;
	void (*invoke)( void*, A*, B* );
};

template<class Signature> class RnSignal;

template<class A, class B>
class RnSignal<void (A*, B*)>
{
public:
	RnSignal() = default;
	RnSignal( const RnSignal& ) = delete;
	RnSignal& operator=( const RnSignal& ) = delete;

	using Delegate = RnDelegate<void (A*, B*)>;

	void Connect( Delegate listener )
	{
		listeners.PushBack( listener );
	}

	// Scan backwards and fill the last matching slot from the tail.
	void Disconnect( Delegate listener )
	{
		for ( Delegate* it = listeners.last; it != listeners.first; )
		{
			--it;

			if ( it->object == listener.object && it->invoke == listener.invoke )
			{
				*it = *--listeners.last;
				return;
			}
		}
	}

	// Dispatch captures the original range. Listeners must keep it valid.
	void Emit( A* a, B* b ) const
	{
		for ( Delegate* it = listeners.first, *stop = listeners.last; it != stop; ++it )
			it->invoke( it->object, a, b );
	}

	RnArray<Delegate> listeners;
};

namespace RnEvent
{
	extern RnSignal<void (RnWorld*, RnBody*)> BodyAdded, BodyRemoved;
	extern RnSignal<void (RnWorld*, RnJoint*)> JointAdded, JointRemoved;
	extern RnSignal<void (RnWorld*, RnContact*)> TouchBegin, TouchEnd;
	extern RnSignal<void (RnBody*, RnShape*)> ShapeAdded, ShapeRemoved;
}
