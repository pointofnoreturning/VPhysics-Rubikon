//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#include "rubikon/body.h"
#include "rubikon/rnmath.inl"
#include "rubikon/joint.h"
#include "rubikon/contact.h"
#include "rubikon/world.h"
#include "rubikon/sphereshape.h"
#include "capsuleshape.h"
#include "rubikon/hullshape.h"
#include "rubikon/meshshape.h"
#include "rubikon/vehicle.h"
#include "rubikon/event.h"
#include "rubikon/array.h"

void RnBody::SleepUnchecked()
{
	asleep = true;
	sleepTime = 0;
	linearVelocity = {};
	angularVelocity = {};
	force = {};
	torque = {};
	ResetSweep();
	world->DeactivateBody( this );
}

static void UnlinkShape( RnBody& body, RnShape* shape )
{
	shape->prev->next = shape->next;
	shape->next->prev = shape->prev;
	shape->prev = shape->next = shape;
	--body.shapeCount;
}

RnBody::~RnBody()
{
	while ( shapeCount > 0 )
	{
		RnShape* shape = static_cast<RnShape*>( shapes.prev );
		UnlinkShape( *this, shape );
		shape->Remove( world->broadphase );
		RnEvent::ShapeRemoved.Emit( this, shape );
		delete shape;
	}
}

RnBody::RnBody( RnWorld* owner )
	: world( owner )
{
}

void RnBody::WakeUp()
{
	if ( type == RnBodyType::Static || !asleep )
		return;

	asleep = false;
	sleepTime = 0;
	world->ActivateBody( this );

	for ( RnContactEdge* edge = contacts; edge; edge = edge->next )
		world->ActivateContact( edge->contact );
}

void RnBody::WakeTouchingBodies()
{
	for ( RnContactEdge* edge = contacts; edge; edge = edge->next )
		if ( edge->other->type == RnBodyType::Dynamic )
			edge->other->WakeUp();

	for ( RnJointEdge* edge = joints; edge; edge = edge->next )
		if ( edge->other->type == RnBodyType::Dynamic )
			edge->other->WakeUp();
}

void RnBody::Sleep()
{
	if ( !asleep )
		SleepUnchecked();
}

static void AttachShape( RnBody& body, RnShape* shape, bool rebuild )
{
	shape->Insert( body.world->broadphase, body.transform );
	shape->prev = body.shapes.prev;
	shape->next = &body.shapes;
	shape->prev->next = shape;
	body.shapes.prev = shape;
	++body.shapeCount;

	if ( rebuild )
		body.RebuildMass();

	RnEvent::ShapeAdded.Emit( &body, shape );
}

RnMeshShape* RnBody::AddMesh( RnBVH* value, const RnMaterial& material, const RnFilter& filter )
{
	if ( !value )
		return nullptr;

	RnMeshShape* shape = new RnMeshShape( this, value, material, filter );
	AttachShape( *this, shape, false );
	return shape;
}

float RnBody::GetVolume() const
{
	float volume = 0;

	for ( RnListNode<RnShape>* node = shapes.next; node != &shapes; node = node->next )
		volume += static_cast<RnShape*>( node )->ComputeVolume();

	return volume;
}

static void UpdateInertia( RnBody& body, const RnVector3 (&rows)[3] )
{
	// Rotate the local tensor into world space: R * I * transpose(R).
	const float (&m)[9] = body.localInertia.elements;

	for ( int i = 0; i < 3; ++i )
	{
		RnVector3 row{ rows[i].Dot( { m[0], m[1], m[2] } ),
		             rows[i].Dot( { m[3], m[4], m[5] } ),
		             rows[i].Dot( { m[6], m[7], m[8] } ) };

		for ( int j = 0; j < 3; ++j )
			body.inverseInertia.elements[3*j + i] = row.Dot( rows[j] );
	}
}

static void UpdateInertia( RnBody& body )
{
	RnVector3 rows[3];
	body.transform.orientation.RotationRows( rows );
	UpdateInertia( body, rows );
}

static void UpdateFrame( RnBody& body )
{
	body.transform.position = body.worldMassCenter - body.transform.orientation.Rotate( body.localMassCenter );

	UpdateInertia( body );
}

static RnMat3 InverseTensor( const RnMat3& tensor )
{
	const float (&m)[9] = tensor.elements;
	return RnGeometryMath::InverseColumns( { m[0], m[1], m[2] }, { m[3], m[4], m[5] }, { m[6], m[7], m[8] } );
}

static void MeasureMotion( RnBody& body )
{
	for ( RnListNode<RnShape>* node = body.shapes.next; node != &body.shapes; node = node->next )
	{
		RnShape* shape = static_cast<RnShape*>( node );
		if ( shape->type == RnShapeType::Mesh )
			continue;

		body.minMotionRadius = std::min( body.minMotionRadius, shape->GetMinMotionRadius() );
		body.maxMotionRadius = std::max( body.maxMotionRadius, shape->GetMaxMotionRadius( body.localMassCenter ) );
	}
}

RnMassProperties RnBody::GetLocalMassProperties() const
{
	if ( type != RnBodyType::Dynamic )
		return {};

	return { 1.0f / inverseMass, InverseTensor( localInertia ), localMassCenter };
}

void RnBody::SetLocalMassProperties( const RnMassProperties& value )
{
	if ( !value.AreValid() || type != RnBodyType::Dynamic )
		return;

	inverseMass = 1.0f / value.mass;
	localInertia = InverseTensor( value.inertia );
	localMassCenter = value.center;
	localMassCenterOffset = {};

	// Reuse the inertia rotation rows.
	RnVector3 rows[3];
	transform.orientation.RotationRows( rows );
	UpdateInertia( *this, rows );
	worldMassCenter = transform.position + RnVector3{ rows[0].Dot( localMassCenter ),
	                                                  rows[1].Dot( localMassCenter ),
	                                                  rows[2].Dot( localMassCenter ) };
	ResetSweep();
	minMotionRadius = FLT_MAX;
	maxMotionRadius = 0;
	MeasureMotion( *this );
}

void RnBody::RebuildMass()
{
	inverseMass = 0;
	localInertia = inverseInertia = {};
	localMassCenter = {};
	worldMassCenter = transform.position;
	ResetSweep();
	minMotionRadius = FLT_MAX;
	maxMotionRadius = 0;

	if ( type == RnBodyType::Static )
		return;

	if ( type == RnBodyType::Dynamic )
	{
		RnMassProperties total{};

		for ( RnListNode<RnShape>* node = shapes.next; node != &shapes; node = node->next )
		{
			RnShape* shape = static_cast<RnShape*>( node );
			if ( shape->type == RnShapeType::Mesh )
				continue;

			RnMassProperties part = shape->ComputeMassProperties();
			total.mass += part.mass;
			total.center += part.center * part.mass;

			for ( int i = 0; i < 9; ++i )
				total.inertia.elements[i] += part.inertia.elements[i];
		}

		if ( total.mass <= 0 )
		{
			// The fallback writes 0.4 directly to both tensors and shifts only the local one.
			inverseMass = 1;
			inverseInertia = { { .4f,0,0, 0,.4f,0, 0,0,.4f } };
			localInertia = rnSteiner( 1, localMassCenterOffset );

			for ( int i : { 0, 4, 8 } )
				localInertia.elements[i] += .4f;

			localMassCenter = localMassCenterOffset;
			worldMassCenter = transform.TransformPoint( localMassCenter );
			return;
		}

		inverseMass = 1.0f / total.mass;
		RnVector3 center = total.center / total.mass;
		RnMat3 shift = rnSteiner( total.mass, center );

		for ( int i = 0; i < 9; ++i )
			total.inertia.elements[i] -= shift.elements[i];

		localInertia = InverseTensor( total.inertia );
		UpdateInertia( *this );
		localMassCenter = center + localMassCenterOffset;
		worldMassCenter = transform.TransformPoint( localMassCenter );
	}

	MeasureMotion( *this );
}

void RnBody::SetType( RnBodyType value, bool wake )
{
	if ( type == value )
		return;

	ResetSweep();

	if ( value == RnBodyType::Static )
	{
		Sleep();
		linearVelocity = angularVelocity = {};
	}

	force = torque = {};

	if ( value != RnBodyType::Dynamic )
	{
		for ( RnContactEdge* edge = contacts; edge; )
		{
			RnContactEdge* current = edge;
			edge = edge->next;

			if ( current->other->type != RnBodyType::Dynamic )
				world->RemoveContact( current->contact, true );
		}
	}

	for ( RnListNode<RnShape>* node = shapes.next; node != &shapes; node = node->next )
		static_cast<RnShape*>( node )->Remove( world->broadphase );

	type = value;

	for ( RnListNode<RnShape>* node = shapes.next; node != &shapes; node = node->next )
		static_cast<RnShape*>( node )->Insert( world->broadphase, transform );

	RebuildMass();

	if ( wake )
		WakeUp();
}

void RnBody::SetLocalMassCenterOffset( RnVector3 const& offset )
{
	if ( localMassCenterOffset.x == offset.x && localMassCenterOffset.y == offset.y &&
	     localMassCenterOffset.z == offset.z )
		return;

	localMassCenterOffset = offset;
	RebuildMass();
}

RnSphereShape* RnBody::AddSphere( const RnSphere& value, const RnMaterial& material, const RnFilter& filter, bool rebuild )
{
	if ( !( value.radius >= RnGeometryMath::HullRadius ) )
		return nullptr;

	RnSphereShape* shape = new RnSphereShape( this, value, material, filter );
	AttachShape( *this, shape, rebuild );
	return shape;
}

RnCapsuleShape* RnBody::AddCapsule( const RnCapsule& value, const RnMaterial& material, const RnFilter& filter, bool rebuild )
{
	if ( !( value.radius >= RnGeometryMath::HullRadius ) )
		return nullptr;

	RnCapsuleShape* shape = new RnCapsuleShape( this, value, material, filter );
	AttachShape( *this, shape, rebuild );
	return shape;
}

RnHullShape* RnBody::AddHull( RnHull* value, const RnMaterial& material, const RnFilter& filter, bool rebuild )
{
	if ( !value )
		return nullptr;

	RnHullShape* shape = new RnHullShape( this, value, material, filter );
	AttachShape( *this, shape, rebuild );
	return shape;
}

void RnBody::RemoveShape( RnShape* shape, bool rebuild )
{
	if ( !shape || shape->body != this || shape->next == shape )
		return;

	for ( RnContactEdge* edge = contacts; edge; )
	{
		RnContact* contact = edge->contact;
		edge = edge->next;

		if ( contact->shapes[0] == shape || contact->shapes[1] == shape )
			world->RemoveContact( contact, true );
	}

	shape->Remove( world->broadphase );
	UnlinkShape( *this, shape );

	if ( rebuild && shape->type != RnShapeType::Mesh )
		RebuildMass();

	RnEvent::ShapeRemoved.Emit( this, shape );
	delete shape;
}

void RnBody::SetGravityScale( float scale, bool wake )
{
	if ( scale == gravityScale )
		return;

	gravityScale = scale;

	if ( wake )
		WakeUp();
}

float RnBody::GetGravityScale() const
{
	return gravityScale;
}

RnPlane3 RnBody::TransformPlaneToLocal( const RnPlane3& plane ) const
{
	RnQuaternion q = transform.orientation;
	return { q.Conjugate().Rotate( plane.normal ),
	         plane.distance - plane.normal.Dot( transform.position ) };
}

RnPlane3 RnBody::TransformPlaneToWorld( const RnPlane3& plane ) const
{
	RnVector3 normal = transform.orientation.Rotate( plane.normal );
	return { normal, plane.distance + normal.Dot( transform.position ) };
}

void RnBody::SetVelocityFromKeyframe( const RnTransform& target, float dt )
{
	if ( type == RnBodyType::Static || !( dt > 0 ) )
		return;

	linearVelocity = (target.TransformPoint( localMassCenter ) - worldMassCenter) / dt;
	RnQuaternion q = transform.orientation;
	RnQuaternion p = target.orientation;

	if ( q.Dot( p ) < 0 )
		p = { -p.x, -p.y, -p.z, -p.w };

	float k = 2 / dt;
	RnQuaternion omega = RnQuaternion{ (p.x-q.x)*k, (p.y-q.y)*k, (p.z-q.z)*k, (p.w-q.w)*k } * q.Conjugate();
	angularVelocity = { omega.x, omega.y, omega.z };

	if ( linearVelocity.LengthSquared() > 0 || angularVelocity.LengthSquared() > 0 )
		WakeUp();
}

void RnBody::AddJoint( RnJointEdge* edge )
{
	++jointCount;
	edge->prev = nullptr;
	edge->next = joints;

	if ( joints )
		joints->prev = edge;

	joints = edge;
}

void RnBody::RemoveJoint( RnJointEdge* edge )
{
	--jointCount;

	if ( edge->prev )
		edge->prev->next = edge->next;

	if ( edge->next )
		edge->next->prev = edge->prev;

	if ( joints == edge )
		joints = edge->next;
}

void RnBody::AddContact( RnContactEdge* edge )
{
	++contactCount;
	edge->prev = nullptr;
	edge->next = contacts;

	if ( contacts )
		contacts->prev = edge;

	contacts = edge;
}

void RnBody::RemoveContact( RnContactEdge* edge )
{
	--contactCount;

	if ( edge->prev )
		edge->prev->next = edge->next;

	if ( edge->next )
		edge->next->prev = edge->prev;

	if ( contacts == edge )
		contacts = edge->next;
}

bool RnBody::IsTouching() const
{
	for ( RnContactEdge* edge = contacts; edge; edge = edge->next )
	{
		const RnContact* contact = edge->contact;

		for ( RnManifold* m = contact->manifolds.first; m != contact->manifolds.last; ++m )
			if ( m->pointCount > 0 )
				return true;
	}

	return false;
}

void RnBody::ResetSweep()
{
	sweepFraction = 0;
	sweepCenter = worldMassCenter;
	sweepOrientation = transform.orientation;
}

RnVector3 RnBody::IntegrateForces( RnVector3 const& gravity, float dt ) const
{
	if ( type != RnBodyType::Dynamic )
		return linearVelocity;

	float damping = 1.0f / ( 1.0f + linearDamping * dt );
	return {
		( linearVelocity.x + dt * ( inverseMass * force.x + gravityScale * gravity.x ) ) * damping,
		( linearVelocity.y + dt * ( inverseMass * force.y + gravityScale * gravity.y ) ) * damping,
		( linearVelocity.z + dt * ( inverseMass * force.z + gravityScale * gravity.z ) ) * damping
	};
}

RnVector3 RnBody::IntegrateTorques( float dt ) const
{
	if ( type != RnBodyType::Dynamic )
		return angularVelocity;

	// The stored local tensor maps torque to acceleration. Invert it for Euler's equations.
	RnMat3 inertia = InverseTensor( localInertia );
	RnQuaternion q = transform.orientation;
	RnVector3 worldOmega = angularVelocity + inverseInertia * torque * dt;
	RnVector3 initial = q.Conjugate().Rotate( worldOmega );
	RnVector3 omega = initial;

	for ( int i = 0; i < 2; ++i )
	{
		// Newton step for I(w - w0) + dt * w cross (I w) = 0.
		RnVector3 momentum = inertia * omega;
		RnVector3 residual = inertia * (omega - initial) + omega.Cross( momentum ) * dt;
		auto column = [&]( RnVector3 axis ) {
			RnVector3 response = inertia * axis;
			return response + (omega.Cross( response ) + axis.Cross( momentum )) * dt;
		};
		RnMat3 inverse = RnGeometryMath::InverseColumns( column( {1,0,0} ), column( {0,1,0} ), column( {0,0,1} ) );
		omega -= inverse * residual;
	}

	RnQuaternion predicted = RnGeometryMath::AdvanceRotation( q, omega * dt, true );
	return predicted.Rotate( omega ) * (1.0f / ( 1.0f + dt * angularDamping ));
}

void RnBody::IntegrateVelocities( const RnVector3& linear, const RnVector3& angular, float dt )
{
	ResetSweep();
	angularVelocity = angular;
	RnVector3 turn = angular * dt;

	if ( turn.LengthSquared() > RnGeometryMath::HalfPi * RnGeometryMath::HalfPi )
		angularVelocity = angular * (RnGeometryMath::HalfPi / turn.Length());

	transform.orientation = RnGeometryMath::AdvanceRotation( transform.orientation, angularVelocity * dt, false );

	linearVelocity = linear;
	RnVector3 travel = linear * dt;

	if ( travel.LengthSquared() > 6400.0f )
		linearVelocity = linear * (80.0f / travel.Length());

	worldMassCenter += linearVelocity * dt;
	UpdateFrame( *this );
}

void RnBody::ApplyLinearPush( const RnVector3& push )
{
	if ( type != RnBodyType::Dynamic )
		return;

	worldMassCenter += push * inverseMass;
	transform.position = worldMassCenter - transform.orientation.Rotate( localMassCenter );
}

void RnBody::ApplyLinearPushAt( const RnVector3& push, const RnVector3& offset )
{
	if ( type != RnBodyType::Dynamic )
		return;

	RnVector3 torque = offset.Cross( push );
	worldMassCenter += push * inverseMass;
	ApplyAngularPush( torque );
}

void RnBody::ApplyAngularPush( const RnVector3& push )
{
	if ( type != RnBodyType::Dynamic )
		return;

	RnVector3 halfTurn = inverseInertia * push * 0.5f;
	RnQuaternion& q = transform.orientation;
	RnVector3 axis{ q.x, q.y, q.z };
	RnVector3 xyz = axis + (halfTurn.Cross( axis ) + halfTurn * q.w);
	float w = q.w - axis.Dot( halfTurn );
	float squared = xyz.LengthSquared() + w*w;

	if ( squared > RnGeometryMath::ZeroThreshold )
	{
		float length = std::sqrt( squared );
		q = { xyz.x / length, xyz.y / length, xyz.z / length, w / length };
	}
	else
	{
		q = {};
	}

	UpdateFrame( *this );
}

bool RnBody::IsTOIPartner( RnContactEdge const* edge ) const
{
	RnBodyType otherType = edge->other->type;
	return otherType == RnBodyType::Static ||
	       ( otherType == RnBodyType::Kinematic && static_cast<int>( edge->contact->type ) == 0 );
}

bool RnBody::HasJointPreventingContinuousCollision() const
{
	for ( RnJointEdge* edge = joints; edge; edge = edge->next )
		if ( edge->joint->ShouldDisableContinuousCollisionDetection() )
			return true;

	return false;
}

bool RnBody::HasLinearJointToDynamicBody() const
{
	if ( type != RnBodyType::Dynamic )
		return false;

	for ( RnJointEdge* edge = joints; edge; edge = edge->next )
	{
		if ( edge->joint->enabled && edge->joint->linearEnabled && edge->other->type == RnBodyType::Dynamic )
			return true;
	}

	return false;
}

bool RnBody::AdvanceToTOI( float fraction )
{
	sweepFraction = std::min( sweepFraction + ( 1 - sweepFraction ) * fraction, 1.0f );
	RnSweep sweep{ sweepFraction, {}, sweepCenter, worldMassCenter, sweepOrientation, transform.orientation };
	RnTransform pose = sweep.At( fraction );
	worldMassCenter = sweepCenter = pose.position;
	transform.orientation = sweepOrientation = pose.orientation;
	UpdateFrame( *this );
	return sweepFraction > 1 - 100 * FLT_EPSILON;
}

void RnBody::IntegrateVelocitiesTOI( float dt )
{
	float remaining = ( 1 - sweepFraction ) * dt;
	sweepOrientation = transform.orientation;
	sweepCenter = worldMassCenter;
	transform.orientation = RnGeometryMath::AdvanceRotation( sweepOrientation, angularVelocity * remaining, false );
	worldMassCenter = sweepCenter + linearVelocity * remaining;
	UpdateFrame( *this );
}

static RnSweep BodySweep( const RnBody& body )
{
	RnQuaternion a = body.sweepOrientation;
	RnQuaternion b = body.transform.orientation;

	if ( a.Dot( b ) < 0 )
		b = { -b.x, -b.y, -b.z, -b.w };

	return { body.sweepFraction, body.localMassCenter, body.sweepCenter, body.worldMassCenter, a, b };
}

static bool MovedSinceSweep( const RnBody& body )
{
	RnQuaternion a = body.sweepOrientation, b = body.transform.orientation;
	RnVector3 p = body.sweepCenter, q = body.worldMassCenter;
	return p.x != q.x || p.y != q.y || p.z != q.z ||
	       a.x != b.x || a.y != b.y || a.z != b.z || a.w != b.w;
}

static bool SensorPair( const RnContact& contact )
{
	return contact.shapes[0]->IsSensor() || contact.shapes[1]->IsSensor();
}

void RnBody::SolveTOI( float dt, bool allowProjection )
{
	RnSweep sweep = BodySweep( *this );
	float first = 1;

	for ( RnContactEdge* edge = contacts; edge; edge = edge->next )
	{
		RnContact* contact = edge->contact;

		if ( !IsTOIPartner( edge ) || SensorPair( *contact ) )
			continue;

		RnSweep other = BodySweep( *edge->other );

		if ( edge->other->type == RnBodyType::Kinematic && sweepFraction > 0 && other.fraction < 1 )
		{
			float t = ( sweepFraction - other.fraction ) / ( 1 - other.fraction );
			other.startRotation = other.At( t ).orientation;
			other.startCenter = other.startCenter.Lerp( other.endCenter, t );
			other.fraction = sweepFraction;
		}

		bool isA = contact->bodies[0] == this;
		first = std::min( first, contact->ComputeTOI( isA ? sweep : other, isA ? other : sweep, first ) );
	}

	if ( AdvanceToTOI( first ) )
		return;

	RnArray<RnContact*> touching;
	size_t manifoldCount = 0;

	for ( RnContactEdge* edge = contacts; edge; edge = edge->next )
	{
		if ( !IsTOIPartner( edge ) )
			continue;

		RnContact* contact = edge->contact;
		RnBody* other = edge->other;

		if ( other->type == RnBodyType::Kinematic )
			contact->SetTOIPose( other, MovedSinceSweep( *other ) ? BodySweep( *other ).At( sweepFraction )
			                                                     : other->transform );

		bool before = contact->IsTouching();
		contact->Collide();

		bool after = contact->IsTouching();

		if ( world->callbacks && before != after )
		{
			if ( after )
				world->callbacks->OnStartTouch( contact );
			else
				world->callbacks->OnEndTouch( contact );
		}

		contact->touchFlags |= ( before ? 2 : 0 ) | ( after ? 4 : 0 );

		if ( after && !SensorPair( *contact ) )
		{
			touching.PushBack( contact );
			manifoldCount += contact->manifolds.Count();
		}
	}

	// Slot zero is the only body whose velocities are written back.
	RnArray<RnVector3> velocities{ linearVelocity, angularVelocity };
	RnArray<unsigned char> constraints( manifoldCount * RnContact::GetMaxConstraintSize() );
	velocities.Reserve( 2 + 2 * touching.size() );

	unsigned char* cursor = constraints.data();

	for ( RnContact* contact : touching )
	{
		bool isA = contact->bodies[0] == this;
		const RnBody* other = contact->bodies[isA ? 1 : 0];
		int index = int( velocities.size() / 2 );
		velocities.PushBack( other->linearVelocity );
		velocities.PushBack( other->angularVelocity );
		cursor += contact->LoadVelocityConstraints( cursor, velocities.data(), isA ? 0 : index,
		                                            isA ? index : 0, dt, false );
	}

	for ( int i = 0; i < 8; ++i )
	{
		cursor = constraints.data();

		for ( RnContact* contact : touching )
			cursor += contact->SolveVelocityConstraints( cursor, velocities.data() );
	}

	for ( int i = 0; i < 16; ++i )
	{
		bool solved = true;

		for ( RnContact* contact : touching )
			solved &= contact->ProjectPositionConstraints( 0.7f );

		if ( solved )
			break;
	}

	for ( RnContactEdge* edge = contacts; edge; edge = edge->next )
		if ( edge->other->type == RnBodyType::Kinematic )
			edge->contact->ClearTOIPose();

	bool projected = MovedSinceSweep( *this );
	linearVelocity = velocities[0];
	angularVelocity = velocities[1];
	IntegrateVelocitiesTOI( dt );

	if ( first == 0 && !( projected && allowProjection ) )
	{
		RnSweep remaining = BodySweep( *this );
		float fallback = 1;

		for ( RnListNode<RnShape>* node = shapes.next; node != &shapes; node = node->next )
			fallback = std::min( fallback, static_cast<RnShape*>( node )->ComputeFallbackTOI( remaining ) );

		if ( !AdvanceToTOI( fallback ) )
			IntegrateVelocitiesTOI( dt );
	}
}

void RnBody::Backup()
{
	worldMassCenter = sweepCenter;
	transform.orientation = sweepOrientation;
	UpdateFrame( *this );
}

static void FinishTransform( RnBody& body, bool wake )
{
	body.worldMassCenter = body.transform.TransformPoint( body.localMassCenter );
	body.ResetSweep();
	body.MoveProxies();

	if ( wake )
	{
		body.WakeUp();

		if ( body.type == RnBodyType::Static )
			body.WakeTouchingBodies();
	}
}

void RnBody::SetPosition( const RnVector3& value, bool wake )
{
	transform.position = value;
	FinishTransform( *this, wake );
}

void RnBody::Translate( const RnVector3& value, bool wake )
{
	SetPosition( transform.position + value, wake );
}

void RnBody::SetOrientation( const RnQuaternion& value, bool wake )
{
	transform.orientation = value;
	UpdateInertia( *this );
	FinishTransform( *this, wake );
}

void RnBody::Rotate( const RnQuaternion& value, bool wake )
{
	SetOrientation( value * transform.orientation, wake );
}

void RnBody::SetTransform( const RnTransform& value, bool wake )
{
	transform = value;
	UpdateInertia( *this );
	FinishTransform( *this, wake );
}

template <>
RnListNode<RnShape>::~RnListNode()
{
}

void RnBody::AdjustWheelSpeculativeTransform( RnTransform& pose )
{
	int index;

	if ( RnVehicle* vehicle = rnFindVehicle( this, &index ) )
	{
		float distance = vehicle->GetWheelCastDistAsFractionOfRadius() * vehicle->GetWheelRadius( index );
		pose.position -= vehicle->GetChassisUp() * distance;
	}
}
