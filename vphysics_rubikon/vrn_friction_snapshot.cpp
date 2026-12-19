//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#include "vrn_object.h"
#include "vrn_util.h"
#include "vrn_environment.h"
#include "vrn_friction_snapshot.h"
#include "vrn_physcollide.h"
#include "rubikon/shape.h"
#include "rubikon/wheelcontact.h"
#include "rubikon/world.h"
#include "rubikon/rnmath.inl"

bool CPhysicsFrictionSnapshot::IsTouching() const
{
	return edge && edge->contact->IsTouching();
}

CPhysicsFrictionSnapshot::CPhysicsFrictionSnapshot( RnBody* b )
	: body(b)
{
	FindFirstContact();
}

CPhysicsFrictionSnapshot::~CPhysicsFrictionSnapshot() = default;

inline bool CPhysicsFrictionSnapshot::FindNextManifold( RnContact* contact )
{
	for ( ; manifold < contact->manifolds.Count(); ++manifold, point = 0 )
	{
		if ( point >= contact->manifolds[manifold].pointCount )
			continue;

		if ( contact->type == RnContactType::Wheel
			&& static_cast<RnWheelContact*>(contact)->IsManifoldCulled(manifold) )
		{
			continue;
		}

		return true;
	}
	return false;
}

inline bool CPhysicsFrictionSnapshot::FindFirstManifold()
{
	manifold = point = 0;
	return FindNextManifold( edge->contact );
}

inline void CPhysicsFrictionSnapshot::FindFirstContact()
{
	edge = body->contacts;
	FindNextContact();
}

void CPhysicsFrictionSnapshot::FindNextContact()
{
	// A nonzero point resumes the current contact after NextFrictionData.
	for ( ; edge; edge = edge->next, manifold = point = 0 )
	{
		IPhysicsObject* other = GetOtherObject();
		if ( other && other->IsTrigger() )
			continue;

		if ( point ? FindNextManifold( edge->contact ) : FindFirstManifold() )
			return;
	}
}

void CPhysicsFrictionSnapshot::NextFrictionData()
{
	if ( edge )
	{
		++point;
		FindNextContact();
	}
}

bool CPhysicsFrictionSnapshot::IsValid()
{
	return edge != nullptr;
}

inline IPhysicsObject* CPhysicsFrictionSnapshot::GetObject() const
{
	return ObjectFromBody( body );
}

inline IPhysicsObject* CPhysicsFrictionSnapshot::GetOtherObject() const
{
	return ObjectFromBody( edge ? edge->other : nullptr );
}

IPhysicsObject* CPhysicsFrictionSnapshot::GetObject( int index )
{
	return index ? GetOtherObject() : GetObject();
}

int CPhysicsFrictionSnapshot::GetMaterial( int index )
{
	if ( !edge )
		return GetObject(index) ? GetObject(index)->GetMaterialIndex() : 0;

	RnContact* c = edge->contact;
	bool second = (body == c->bodies[1]) == (index == 0);
	return GetContactSurfaceProp(*c,c->manifolds[manifold],second);
}

void CPhysicsFrictionSnapshot::GetContactPoint( Vector& out )
{
	RnVector3 v{};
	if ( edge )
	{
		RnContact* c = edge->contact;
		v = c->bodies[0]->transform.TransformPoint( c->manifolds[manifold].points[point].localPointA );
	}

	out = VrnToSource::Unitless( v );
}

void CPhysicsFrictionSnapshot::GetSurfaceNormal( Vector& out )
{
	RnVector3 n{0,0,1};
	if ( edge )
	{
		RnContact* c = edge->contact;
		n = c->manifolds[manifold].normal;
		if ( c->bodies[0] != body )
			n = -n;
	}

	out = VrnToSource::Unitless( n );
}

float CPhysicsFrictionSnapshot::GetNormalForce()
{
	if ( !edge || !body->userData )
		return 0;

	CPhysicsEnvironment* env = ObjectFromBody(body)->environment;
	if ( !env || !env->timestep )
		return 0;

	return edge->contact->manifolds[manifold].points[point].normalImpulse * (1 / env->timestep);
}

float CPhysicsFrictionSnapshot::GetEnergyAbsorbed()
{
	return 0;
}

void CPhysicsFrictionSnapshot::RecomputeFriction()
{
}

void CPhysicsFrictionSnapshot::ClearFrictionForce()
{
}

void CPhysicsFrictionSnapshot::MarkContactForDelete()
{
	if ( edge && !VectorContains( marked, edge->contact ) )
		marked.push_back( edge->contact );
}

void CPhysicsFrictionSnapshot::DeleteAllMarkedContacts( bool wake )
{
	if ( marked.empty() )
		return;

	for ( RnContact* c : marked )
		body->world->RemoveContact( c, wake );

	marked.clear();
	edge = nullptr;
}

float CPhysicsFrictionSnapshot::GetFrictionCoefficient()
{
	if ( !edge )
		return 0;

	RnShape** shapes = edge->contact->shapes;
	return std::sqrt( shapes[0]->material.friction * shapes[1]->material.friction );
}
