//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#include "vrn_motion_controller.h"
#include "vrn_util.h"

#include <algorithm>

void CPhysicsMotionController::SetEventHandler( IMotionEvent* handler )
{
	this->handler = handler;
}

void CPhysicsMotionController::AttachObject( IPhysicsObject* pObject, bool )
{
	if ( !pObject || pObject->IsStatic() )
		return;

	CPhysicsObject* o = static_cast<CPhysicsObject*>(pObject);
	std::vector<CPhysicsObject*>& list = tracked.objects;
	if ( VectorContains( list, o ) )
		return;

	list.push_back(o);
	o->AddDestroyedListener(&tracked);
	if ( tracked.attachment )
		tracked.attachment->OnVRnObjectAttached(o);
}

void CPhysicsMotionController::DetachObject( IPhysicsObject* pObject )
{
	std::vector<CPhysicsObject*>& list = tracked.objects;
	auto it = std::find(list.begin(),list.end(),pObject);
	if ( it == list.end() )
		return;

	CPhysicsObject* o = *it;
	*it = list.back();
	list.pop_back();
	o->RemoveDestroyedListener(&tracked);
	if ( tracked.attachment )
		tracked.attachment->OnVRnObjectDetached(o,false);
}

int CPhysicsMotionController::CountObjects()
{
	return int(tracked.objects.size());
}

void CPhysicsMotionController::GetObjects( IPhysicsObject** pObjectList )
{
	std::copy(tracked.objects.begin(),tracked.objects.end(),pObjectList);
}

void CPhysicsMotionController::ClearObjects()
{
	std::vector<CPhysicsObject*> objects = std::move(tracked.objects);

	for ( CPhysicsObject* o : objects )
	{
		o->RemoveDestroyedListener(&tracked);
		if ( tracked.attachment )
			tracked.attachment->OnVRnObjectDetached(o,false);
	}
}

void CPhysicsMotionController::WakeObjects()
{
	for ( CPhysicsObject* o : tracked.objects )
		o->Wake();
}

void CPhysicsMotionController::SetPriority( priority_t priority )
{
	this->priority = priority == LOW_PRIORITY ? 400 : priority == HIGH_PRIORITY ? 1601 : 500;
}

CPhysicsMotionController::CPhysicsMotionController( IMotionEvent* arg0 )
	: handler(arg0)
{
}

void CPhysicsMotionController::InitFromTemplate( vphysics_save_motioncontroller_t const& saved )
{
	priority = saved.m_nPriority;
	for ( int i = 0; i < saved.m_objectList.Count(); ++i )
		AttachObject(saved.m_objectList[i],true);
}

CPhysicsMotionController::~CPhysicsMotionController()
{
}

void CPhysicsMotionController::WriteToTemplate( vphysics_save_motioncontroller_t& saved )
{
	saved.m_nPriority = priority;
	saved.m_objectList.AddMultipleToTail(CountObjects());
	GetObjects(saved.m_objectList.Base());
}

void CPhysicsMotionController::OnPreSimulate( float dt )
{
	if ( !handler )
		return;

	for ( CPhysicsObject* object : tracked.objects )
	{
		if ( !object->IsMoveable() || object->IsAsleep() )
			continue;

		Vector linear(0,0,0), angular(0,0,0);
		IMotionEvent::simresult_e result = handler->Simulate(this,object,dt,linear,angular);
		linear *= dt;
		angular *= dt;
		Vector impulse = linear;
		if ( result == IMotionEvent::SIM_LOCAL_FORCE || result == IMotionEvent::SIM_LOCAL_ACCELERATION )
		{
			object->LocalToWorldVector(&impulse,linear);
		}

		switch ( result )
		{
			case IMotionEvent::SIM_NOTHING: break;
			case IMotionEvent::SIM_LOCAL_ACCELERATION:
			case IMotionEvent::SIM_GLOBAL_ACCELERATION:
				object->AddVelocity(&impulse,&angular);
				break;
			case IMotionEvent::SIM_LOCAL_FORCE:
			case IMotionEvent::SIM_GLOBAL_FORCE:
				object->ApplyForceCenter(impulse);
				object->LocalToWorldVector(&impulse,angular);
				object->ApplyTorqueCenter(impulse);
				break;
			default: Warning("Invalid motion event\n");
		}
	}
}

int CPhysicsMotionController::GetPriority() const
{
	return priority;
}
