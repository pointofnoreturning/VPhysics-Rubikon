//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#include "vrn_contact_listener.h"
#include "tier1/convar.h"
#include "vrn_util.h"
#include "vrn_object.h"
#include "vrn_physcollide.h"
#include "rubikon/contact.h"
#include "rubikon/rnmath.inl"
#include <bit>

static ConVar vrn_friction_energy_scale( "vrn_friction_energy_scale", "1", FCVAR_CHEAT );
static ConVar vrn_debug_collision_surfaces( "vrn_debug_collision_surfaces", "0", FCVAR_CHEAT,
	"Print the surface props of every collision event sent to the game." );
static ConVar vrn_collision_events_all( "vrn_collision_events_all", "1", 0, "" );

bool VRnPhysicsContactListener::RemoveTouchCount( CPhysicsObject* a, CPhysicsObject* b )
{
	std::lock_guard lock(touchMutex);
	auto it = touchCounts.find({a,b});
	if ( it == touchCounts.end() || --it->second > 0 )
		return false;

	touchCounts.erase(it);
	return true;
}

void VRnPhysicsContactListener::RemoveTouchCounts( CPhysicsObject* object )
{
	std::lock_guard lock(touchMutex);
	std::erase_if(touchCounts,[&]( const std::pair<const Pair, int>& item )
	{
		return item.first.first == object || item.first.second == object;
	});
}

using Pair = VRnPhysicsContactListener::Pair;

static bool Live( Pair p )
{
	return p.first && p.second && !((p.first->callbacks | p.second->callbacks) & CALLBACK_MARKED_FOR_DELETE);
}

static float Approach( const RnContact& c, const RnManifold& m )
{
	auto at = [&]( RnBody* b )
	{
		return b->linearVelocity + b->angularVelocity.Cross( m.worldPoint - b->worldMassCenter );
	};

	return (at(c.bodies[0]) - at(c.bodies[1])).Dot( m.normal );
}

static unsigned ThreadSlot()
{
	static std::atomic<unsigned> next{};
	thread_local unsigned slot = next++;
	return slot;
}

// Workers own separate vectors until Step joins them.
template<class T>
void VRnPhysicsContactListener::VRnPhysicsEventTracker<T>::Push( T value )
{
	unsigned slot = ThreadSlot();
	if ( slot >= 63 )
	{
		// Keep the final slot shared if worker pools are repeatedly recreated.
		static std::mutex overflow;
		std::lock_guard lock(overflow);
		slot = 63;
		queues[slot].push_back(std::move(value));
	}
	else
	{
		queues[slot].push_back(std::move(value));
	}

	mask.fetch_or(1ull << slot);
}

template<class T> template<class F>
void VRnPhysicsContactListener::VRnPhysicsEventTracker<T>::Drain( F visitor )
{
	for ( unsigned long long bits = mask.exchange(0); bits; bits &= bits-1 )
	{
		std::vector<T>& queue = queues[std::countr_zero(bits)];
		std::vector<T> batch;
		batch.swap(queue);

		for ( T& item : batch )
			visitor(item);

		batch.clear();
		if ( queue.empty() )
			queue.swap(batch);
	}
}

bool VRnPhysicsContactListener::ShouldCollide( RnBody* first, RnBody* second )
{
	CPhysicsObject* a = ObjectFromBody(first);
	CPhysicsObject* b = ObjectFromBody(second);
	if ( !Live({a,b}) )
		return false;

	if ( !solver )
		return true;

	if ( (a->gameData == b->gameData && ((a->gameFlags | b->gameFlags) & 0x8000))
		|| (a->gameFlags & b->gameFlags & 2)
		|| (a->shadow && b->shadow) )
	{
		return false;
	}

	std::lock_guard lock(solverMutex);
	return solver->ShouldCollide(a,b,a->gameData,b->gameData) != 0;
}

void VRnPhysicsContactListener::VRnPhysicsCollisionData::GetSurfaceNormal( Vector& out )
{
	out = VrnToSource::Unitless(info.normal);
}

void VRnPhysicsContactListener::VRnPhysicsCollisionData::GetContactPoint( Vector& out )
{
	out = VrnToSource::Unitless(info.point);
}

void VRnPhysicsContactListener::VRnPhysicsCollisionData::GetContactSpeed( Vector& out )
{
	out = VrnToSource::Unitless(info.speed);
}

VRnPhysicsContactListener::VRnPhysicsCollisionInfo::VRnPhysicsCollisionInfo( Pair pair )
	: objects(pair)
	, surfaces{pair.first->GetMaterialIndex(),pair.second->GetMaterialIndex()}
{
}

VRnPhysicsContactListener::VRnPhysicsCollisionInfo::VRnPhysicsCollisionInfo(
	CPhysicsObject* a, CPhysicsObject* b, const RnContact& c, const RnManifold& m, float work )
	: objects(a,b)
	, energy(work)
{
	bool reverse = ObjectFromBody(c.bodies[0]) != a;
	normal = reverse ? -m.normal : m.normal;
	point = c.bodies[0]->transform.TransformPoint( m.points[0].localPointA );
	// Keep the public speed vector zero and compute a separate
	// relative velocity from the previous frame for collisionSpeed.
	auto at = []( CPhysicsObject* o, RnVector3 local )
	{
		RnBody* b = o->body;
		RnVector3 offset = b->transform.orientation.Rotate( local - b->localMassCenter );
		return o->lastLinear + o->lastAngular.Cross( offset );
	};

	RnVector3 va = at(ObjectFromBody(c.bodies[0]),m.points[0].localPointA);
	RnVector3 vb = at(ObjectFromBody(c.bodies[1]),m.points[0].localPointB);
	relativeVelocity = reverse ? va - vb : vb - va;
	collisionSpeed = std::abs(relativeVelocity.Dot( normal ));
	approach = Approach(c,m);
	surfaces[0] = GetContactSurfaceProp(c,m,reverse);
	surfaces[1] = GetContactSurfaceProp(c,m,!reverse);
	linear[0] = a->body->linearVelocity;
	linear[1] = b->body->linearVelocity;
	angular[0] = a->body->angularVelocity;
	angular[1] = b->body->angularVelocity;
}

void VRnPhysicsContactListener::OnStartTouch( RnContact* c )
{
	Touch(c,true);
}

void VRnPhysicsContactListener::OnEndTouch( RnContact* c )
{
	Touch(c,false);
	if ( !deferred )
		FlushCallbacks();
}

void VRnPhysicsContactListener::Touch( RnContact* c, bool start )
{
	CPhysicsObject* a = ObjectFromBody(c->bodies[0]);
	CPhysicsObject* b = ObjectFromBody(c->bodies[1]);
	if ( !events || !Live({a,b}) )
		return;

	bool fluid = a->fluid || b->fluid;
	if ( fluid || a->trigger || b->trigger )
	{
		auto track = [&]( CPhysicsObject* owner, CPhysicsObject* other )
		{
			if ( fluid ? !owner->fluid : !owner->trigger )
				return;

			Pair key{owner,other};
			if ( start )
			{
				std::lock_guard lock(touchMutex);
				if ( ++touchCounts[key] != 1 )
					return;
			}
			else if ( !RemoveTouchCount(owner,other) )
			{
				return;
			}

			if ( !fluid )
				(start ? enters : leaves).Push(key);
			else if ( other->callbacks & CALLBACK_FLUID_TOUCH )
				(start ? fluidStarts : fluidEnds).Push(key);
		};

		track(a,b);
		track(b,a);
		return;
	}

	bool collision = (a->callbacks & b->callbacks & CALLBACK_GLOBAL_COLLISION)
		&& (!a->fixed || (b->callbacks & CALLBACK_GLOBAL_COLLIDE_STATIC))
		&& (!b->fixed || (a->callbacks & CALLBACK_GLOBAL_COLLIDE_STATIC));

	bool shadow = (a->callbacks ^ b->callbacks) & CALLBACK_SHADOW_COLLISION;
	if ( start && (collision || shadow) )
	{
		const RnManifold* best = nullptr;
		float maximum = 0;

		for ( RnManifold& m : c->manifolds )
		{
			if ( !m.pointCount )
				continue;

			float approach = Approach(*c,m);
			if ( approach > maximum )
			{
				best = &m;
				maximum = approach;
			}
		}

		if ( best
			&& (shadow
			|| vrn_collision_events_all.GetBool()
			|| (collisionCount < 8
				&& a->surfaceMaterial != 88
				&& b->surfaceMaterial != 88
				&& std::abs((a->GetVelocity() - b->GetVelocity()).Dot( best->normal )) >= 70)) )
		{
			VRnPhysicsCollisionEvent entry{{},{VRnPhysicsCollisionInfo(a,b,*c,*best,0)}};
			vcollisionevent_t& e = entry.event;
			e.pObjects[0] = a;
			e.pObjects[1] = b;
			e.surfaceProps[0] = entry.data.info.surfaces[0];
			e.surfaceProps[1] = entry.data.info.surfaces[1];
			e.isCollision = collision;
			e.isShadowCollision = shadow;
			e.deltaCollisionTime = 100;
			e.collisionSpeed = entry.data.info.collisionSpeed;
			collisions.Push(entry);
			++collisionCount;
		}
	}

	int flags = a->callbacks | b->callbacks;

	if ( !(flags & CALLBACK_GLOBAL_TOUCH)
		|| (!(flags & CALLBACK_GLOBAL_TOUCH_STATIC) && (a->fixed || b->fixed)) )
	{
		return;
	}

	if ( !start )
		ends.Push({VRnPhysicsCollisionInfo({a,b})});
	else if ( c->manifolds.Count() )
		starts.Push({VRnPhysicsCollisionInfo(a,b,*c,*c->manifolds.first,0)});
}

void VRnPhysicsContactListener::CaptureVelocities()
{
	for ( unsigned long long bits = collisions.mask.load(); bits; bits &= bits-1 )
	{
		for ( VRnPhysicsContactListener::VRnPhysicsCollisionEvent& entry : collisions.queues[std::countr_zero(bits)] )
		{
			VRnPhysicsCollisionInfo& info = entry.data.info;
			if ( info.captured )
				continue;

			auto [a,b] = info.objects;
			info.postLinear[0] = a->body->linearVelocity;
			info.postLinear[1] = b->body->linearVelocity;
			info.postAngular[0] = a->body->angularVelocity;
			info.postAngular[1] = b->body->angularVelocity;
			info.captured = true;
		}
	}
}

void VRnPhysicsContactListener::ProcessFriction( float dt )
{
	if ( !events || dt <= 0 )
		return;

	auto eligible = []( CPhysicsObject* o )
	{
		return o && !o->trigger && !o->fluid && (o->callbacks & CALLBACK_GLOBAL_FRICTION);
	};

	float scale = vrn_friction_energy_scale.GetFloat()/dt;

	for ( RnBody* body : world->activeBodies )
	{
		CPhysicsObject* a = ObjectFromBody(body);
		if ( !eligible(a) || body->inverseMass <= 0 )
			continue;

		for ( RnContactEdge* edge = body->contacts; edge; edge = edge->next )
		{
			CPhysicsObject* b = ObjectFromBody(edge->other);
			RnContact* c = edge->contact;
			if ( !eligible(b) || !c->IsTouching() )
				continue;

			RnBody* first = c->bodies[0];
			RnBody* second = c->bodies[1];

			for ( RnManifold& m : c->manifolds )
			{
				if ( !m.pointCount )
					continue;

				RnVector3 relative = first->linearVelocity + first->angularVelocity.Cross( m.worldPoint - first->worldMassCenter )
					- second->linearVelocity - second->angularVelocity.Cross( m.worldPoint - second->worldMassCenter );
				RnVector3 impulse = m.tangents[0] * m.tangentImpulses[0] + m.tangents[1] * m.tangentImpulses[1];
				float slide = impulse.Dot( relative );
				float twist = (first->angularVelocity - second->angularVelocity).Dot( m.normal )*m.twistImpulse;

				float energy = (std::max(0.f,slide)+std::max(0.f,twist))*body->inverseMass*scale;
				if ( energy > 75 )
					friction.Push({VRnPhysicsCollisionInfo(a,b,*c,m,energy)});
			}
		}
	}

	if ( !deferred )
		FlushCallbacks();
}

void VRnPhysicsContactListener::FlushCallbacks()
{
	if ( !events || flushing )
		return;

	flushing = true;
	CaptureVelocities();
	// Step has joined the workers. Keep each queue alive until the selected
	// events have been delivered, including across nested contact callbacks.
	unsigned long long bits = collisions.mask.exchange(0);
	std::vector<VRnPhysicsCollisionEvent> batch[64];

	for ( unsigned long long pending = bits; pending; pending &= pending-1 )
	{
		int slot = std::countr_zero(pending);
		batch[slot].swap(collisions.queues[slot]);

		for ( VRnPhysicsContactListener::VRnPhysicsCollisionEvent& e : batch[slot] )
		{
			VRnPhysicsCollisionEvent*& best = strongest[e.data.info.objects];
			if ( !best || e.data.info.approach > best->data.info.approach )
				best = &e;
		}
	}

	for ( auto [pair,entry] : strongest )
	{
		if ( !Live(pair) )
			continue;

		VRnPhysicsCollisionInfo& info = entry->data.info;
		auto set = [&]( CPhysicsObject* o, int i, bool post )
		{
			o->savedLinear = post ? info.postLinear[i] : info.linear[i];
			o->savedAngular = post ? info.postAngular[i] : info.angular[i];
			o->useSavedVelocity = true;
		};

		auto [a,b] = pair;
		entry->event.pInternalData = &entry->data;
		set(a,0,false);
		set(b,1,false);
		events->PreCollision(&entry->event);
		set(a,0,true);
		set(b,1,true);
		events->PostCollision(&entry->event);
		a->useSavedVelocity = b->useSavedVelocity = false;
	}

	strongest.clear();

	for ( ; bits; bits &= bits-1 )
	{
		int slot = std::countr_zero(bits);
		batch[slot].clear();
		if ( collisions.queues[slot].empty() )
			batch[slot].swap(collisions.queues[slot]);
	}

	starts.Drain([&](VRnPhysicsCollisionData& d)
	{
		auto [a,b] = d.info.objects;
		if ( Live({a,b}) )
			events->StartTouch(a,b,&d);
	});

	enters.Drain([&](Pair p)
	{
		if ( Live(p) )
			events->ObjectEnterTrigger(p.first,p.second);
	});

	fluidStarts.Drain([&](Pair p)
	{
		if ( Live(p) )
			events->FluidStartTouch(p.second,p.first->fluid);
	});

	friction.Drain([&](VRnPhysicsCollisionData& d)
	{
		VRnPhysicsCollisionInfo& i = d.info;
		if ( Live(i.objects) )
			events->Friction(i.objects.first,i.energy,i.surfaces[0],i.surfaces[1],&d);
	});

	ends.Drain([&](VRnPhysicsCollisionData& d)
	{
		auto [a,b] = d.info.objects;
		if ( Live({a,b}) )
			events->EndTouch(a,b,&d);
	});

	leaves.Drain([&](Pair p)
	{
		if ( Live(p) )
			events->ObjectLeaveTrigger(p.first,p.second);
	});

	fluidEnds.Drain([&](Pair p)
	{
		if ( Live(p) )
			events->FluidEndTouch(p.second,p.first->fluid);
	});

	collisionCount = 0;
	flushing = false;
}
