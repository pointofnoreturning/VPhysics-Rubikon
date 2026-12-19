//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#include "vrn_spring.h"
#include "vrn_util.h"
#include "rubikon/body.h"
#include "rubikon/distancejoint.h"
#include "rubikon/rnmath.inl"
#include "rubikon/world.h"
#include <cmath>
#include <cstring>

CPhysicsSpring::CPhysicsSpring( RnWorld* owner, CPhysicsObject* first, CPhysicsObject* second, springparams_t* params )
	: world(owner)
	, onlyStretch(params->onlyStretch)
	, localStart(SourceToVrn::Unitless(params->startPosition))
	, localEnd(SourceToVrn::Unitless(params->endPosition))
	, naturalLength(params->naturalLength)
	, relativeDamping(params->relativeDamping)
{
	start.attachment = end.attachment = this;
	start.SetObject(first);
	end.SetObject(second);

	RnBody* a = first->body;
	RnBody* b = second->body;
	if ( !params->useLocalPositions )
	{
		localStart = a->transform.InverseTransformPoint( localStart );
		localEnd = b->transform.InverseTransformPoint( localEnd );
	}

	joint = world->AddDistanceJoint(a,{localStart,{0,0,0,1}},b,{localEnd,{0,0,0,1}},true);
	joint->SetLength(naturalLength);
	joint->EnableSpring();
	joint->SetSpringOnlyStretch(onlyStretch);
	joint->SetRelativeDamping(relativeDamping);
	SetParameters(params->constant,params->damping);
}

CPhysicsSpring::~CPhysicsSpring()
{
	if ( joint )
		world->RemoveJoint(joint);
}

void CPhysicsSpring::OnVRnObjectDetached( CPhysicsObject*, bool destroyed )
{
	if ( destroyed && joint )
	{
		world->RemoveJoint(joint);
		joint = nullptr;
	}
}

IPhysicsObject* CPhysicsSpring::GetStartObject()
{
	return start.object;
}

IPhysicsObject* CPhysicsSpring::GetEndObject()
{
	return end.object;
}

void CPhysicsSpring::GetEndpoints( Vector* worldPositionStart, Vector* worldPositionEnd )
{
	if ( !joint )
		return;

	if ( worldPositionStart )
		*worldPositionStart = VrnToSource::Unitless(start.object->body->transform.TransformPoint( localStart ));

	if ( worldPositionEnd )
		*worldPositionEnd = VrnToSource::Unitless(end.object->body->transform.TransformPoint( localEnd ));
}

void CPhysicsSpring::SetParameters( float stiffness, float drag )
{
	constant = stiffness;
	damping = drag;
	if ( joint )
		joint->SetSpringStiffnessAndDamping(constant > 0 ? constant : 0,damping > 0 ? damping : 0);
}

void CPhysicsSpring::SetSpringConstant( float value )
{
	SetParameters(value,damping);
}

void CPhysicsSpring::SetSpringDamping( float value )
{
	SetParameters(constant,value);
}

void CPhysicsSpring::SetSpringLength( float value )
{
	if ( std::fabs(value - naturalLength) <= 0.001f )
		return;

	naturalLength = value;
	if ( joint )
		joint->SetLength(value);
}

void CPhysicsSpring::WriteToTemplate( vphysics_save_cphysicsspring_t& saved )
{
	if ( !joint )
	{
		std::memset(static_cast<void*>(&saved),0,sizeof(saved));
		return;
	}

	saved.constant = constant;
	saved.naturalLength = naturalLength;
	saved.damping = damping;
	saved.relativeDamping = relativeDamping;
	saved.startPosition = VrnToSource::Unitless(localStart);
	saved.endPosition = VrnToSource::Unitless(localEnd);
	saved.useLocalPositions = true;
	saved.onlyStretch = onlyStretch;
	saved.pObjStart = start.object;
	saved.pObjEnd = end.object;
}
