//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

//

#include "vrn_object.h"
#include "vrn_util.h"
#include "vrn_shadow_controller.h"
#include "tier1/convar.h"
#include "vrn_object_save.h"
#include "vrn_environment.h"
#include "vrn_physcollide.h"
#include "vrn_friction_snapshot.h"
#include "vrn_surfaceprops.h"
#include "rubikon/broadphase.h"
#include "rubikon/contact.h"
#include "rubikon/hullshape.h"
#include "rubikon/joint.h"
#include "rubikon/sphereshape.h"
#include "rubikon/world.h"
#include "mathlib/mathlib.h"

static ConVar vrn_object_clamp_velocities( "vrn_object_clamp_velocities", "1", FCVAR_REPLICATED );

void StoreVelocity( RnBody* body, RnVector3& field, RnVector3 value )
{
	if ( body->type == RnBodyType::Static )
		return;

	if ( value.LengthSquared() > 0 )
		body->WakeUp();

	field = value;
}

constexpr RnFilter filters[] = { {{1,0,0,0,20}}, {{2,0,0,0,20}}, {{4,0,0,0,7}}, {{8}}, {{16,0,0,0,3}} };

CPhysicsObject::CPhysicsObject( RnBody* b, CPhysCollide* model, CPhysicsEnvironment* env,
	bool isStatic, int index, const objectparams_t* p )
	: gameData(p->pGameData)
	, name(p->pName ? p->pName : "NoName")
	, collide(model)
	, fixed(isStatic)
	, material(std::max(0,index))
	, mass(p->mass)
	, invMass(mass ? 1/mass : 0)
	, collisions(p->enableCollisions)
	, volume(p->volume)
	, inertiaLimit(p->rotInertiaLimit)
	, body(b)
	, environment(env)
	, world(b->world)
{
	body->userData = this;
	body->linearDamping = p->damping;
	body->angularDamping = p->rotdamping;
	previous = body->transform;
	startPose.orientation.w = endPose.orientation.w = 1;
	if ( !fixed )
	{
		Vector v, w;
		GetVelocity( &v, &w );
		implicitLinear = SourceToVrn::Unitless(v);
		implicitAngular = SourceToVrn::Unitless(w);
		if ( !IsSphere() && p->dragCoefficient )
			drag = angularDrag = p->dragCoefficient;

		EnableDrag( drag != 0 );
	}

	if ( IsSphere() )
	{
		float r = InchesToMetres * GetSphereRadius();
		float i = (0.4f * r) * r;
		unitInertia = {i,i,i};
	}
	else if ( model )
	{
		unitInertia = model->inertia;
	}

	unitInertia *= (p->inertia > 0 ? std::min(p->inertia,1e18f) : 1);
	CalculateLocalInertia();
	if ( model )
		center = model->center;

	if ( p->massCenterOverride )
	{
		overrideCenter = true;
		center = SourceToVrn::Unitless(*p->massCenterOverride);
	}

	UpdateMaterialProperties();
	UpdateLayer();
	CalculateBuoyancy();
}

CPhysicsObject::~CPhysicsObject()
{
	callbacks |= 0x400;
	RemoveShadowController();

	while ( listeners.Count() )
	{
		IVRnObjectDestroyedListener* listener = listeners.Tail();
		listeners.RemoveMultipleFromTail( 1 );
		listener->OnVRnObjectDestroyed( this );
	}

	if ( environment )
		environment->RemoveDirtyStaticBody( body );

	world->RemoveBody( body );
	if ( environment )
		environment->contactListener.RemoveTouchCounts(this);

	for ( RnHull* hull : inflatedHulls )
		rnDestroyHull( hull );
}

bool CPhysicsObject::IsStatic() const
{
	return fixed;
}

bool CPhysicsObject::IsAsleep() const
{
	return body->activeIndex < 0;
}

bool CPhysicsObject::IsTrigger() const
{
	return trigger;
}

bool CPhysicsObject::IsFluid() const
{
	return fluid != nullptr;
}

bool CPhysicsObject::IsHinged() const
{
	return hinged;
}

bool CPhysicsObject::IsCollisionEnabled() const
{
	return collisions;
}

bool CPhysicsObject::IsGravityEnabled() const
{
	return !fixed && body->GetGravityScale() != 0;
}

bool CPhysicsObject::IsDragEnabled() const
{
	return dragEnabled;
}

bool CPhysicsObject::IsMotionEnabled() const
{
	return !motionDisabled;
}

bool CPhysicsObject::IsMoveable() const
{
	return !motionDisabled && !fixed;
}

void CPhysicsObject::EnableCollisions( bool enable )
{
	collisions = enable;
	UpdateLayer();
}

void CPhysicsObject::EnableGravity( bool enable )
{
	if ( !fixed )
		body->SetGravityScale( enable ? 1 : 0, !motionDisabled );
}

void CPhysicsObject::EnableDrag( bool enable )
{
	if ( !fixed && !IsSphere() )
		dragEnabled = enable;
}

void CPhysicsObject::SetGameData( void* pGameData )
{
	gameData = pGameData;
}

void* CPhysicsObject::GetGameData() const
{
	return gameData;
}

void CPhysicsObject::SetGameFlags( unsigned short userFlags )
{
	gameFlags = userFlags;
}

unsigned short CPhysicsObject::GetGameFlags() const
{
	return gameFlags;
}

void CPhysicsObject::SetGameIndex( unsigned short gameIndex )
{
	this->gameIndex = gameIndex;
}

unsigned short CPhysicsObject::GetGameIndex() const
{
	return gameIndex;
}

void CPhysicsObject::SetCallbackFlags( unsigned short callbackflags )
{
	callbacks = callbackflags;
}

unsigned short CPhysicsObject::GetCallbackFlags() const
{
	return callbacks;
}

void CPhysicsObject::Sleep()
{
	if ( body->type != RnBodyType::Static )
		body->Sleep();
}

void CPhysicsObject::RecheckContactPoints()
{
	RecheckContactPoints( false );
}

float CPhysicsObject::GetMass() const
{
	return mass;
}

float CPhysicsObject::GetInvMass() const
{
	return invMass;
}

Vector CPhysicsObject::GetInertia() const
{
	return fixed ? Vector(1,1,1) : VrnToSource::Unitless( inertia.Abs() );
}

Vector CPhysicsObject::GetInvInertia() const
{
	return fixed ? Vector(1,1,1) : VrnToSource::Unitless( inverseInertia.Abs() );
}

void CPhysicsObject::SetInertia( const Vector& inertia )
{
	SetInertiaInMetres( SourceToVrn::Unitless(inertia).Abs() );
}

void CPhysicsObject::SetBuoyancyRatio( float ratio )
{
	buoyancy = ratio;
}

int CPhysicsObject::GetMaterialIndex() const
{
	return material;
}

unsigned int CPhysicsObject::GetContents() const
{
	return contents;
}

void CPhysicsObject::SetContents( unsigned int contents )
{
	this->contents = contents;
}

float CPhysicsObject::GetSphereRadius() const
{
	return IsSphere() ? static_cast<RnSphereShape*>(body->shapes.next)->GetSphere().radius : 0;
}

Vector CPhysicsObject::GetMassCenterLocalSpace() const
{
	return VrnToSource::Unitless( body->localMassCenter );
}

void CPhysicsObject::SetVelocityInstantaneous( const Vector* velocity, const AngularImpulse* angularVelocity )
{
	SetVelocity( velocity, angularVelocity );
}

float CPhysicsObject::CalculateLinearDrag( const Vector& unitDirection ) const
{
	return GetLinearDragInDirection( SourceToVrn::Unitless(unitDirection) );
}

float CPhysicsObject::CalculateAngularDrag( const Vector& objectSpaceRotationAxis ) const
{
	return GetAngularDragInDirection( SourceToVrn::Unitless(objectSpaceRotationAxis) ) * SourceToVrn::RadiansPerDegree;
}

IPhysicsShadowController* CPhysicsObject::GetShadowController() const
{
	return shadow;
}

const CPhysCollide* CPhysicsObject::GetCollide() const
{
	return collide;
}

const char* CPhysicsObject::GetName() const
{
	return name.c_str();
}

IPhysicsFrictionSnapshot* CPhysicsObject::CreateFrictionSnapshot()
{
	return new CPhysicsFrictionSnapshot( body );
}

void CPhysicsObject::DestroyFrictionSnapshot( IPhysicsFrictionSnapshot* pSnapshot )
{
	delete pSnapshot;
}

float CPhysicsObject::GetBuoyancyRatio() const
{
	return buoyancy;
}

bool CPhysicsObject::IsAttachedToConstraint( bool externalOnly ) const
{
	for ( RnJointEdge* edge = body->joints; edge; edge = edge->next )
	{
		if ( !externalOnly || !edge->joint->userData )
			return true;
	}

	return false;
}

void CPhysicsObject::Wake()
{
	if ( body->type != RnBodyType::Static )
		body->WakeUp();
	else if ( environment )
		environment->AddDirtyStaticBody( body );
}

void CPhysicsObject::EnableMotion( bool enable )
{
	if ( fixed || enable != motionDisabled )
		return;

	motionDisabled = !enable;
	UpdateLayer();
	if ( enable && hinged )
		BecomeHinged( hingeAxis );
}

bool CPhysicsObject::IsControlledByGame() const
{
	return (shadow && !shadow->IsPhysicallyControlled()) || (callbacks & 0x2000);
}

void CPhysicsObject::UpdateLayer()
{
	int layer = 0;
	if ( !fixed )
	{
		bool stationary = (hints & 2) || motionDisabled;
		if ( !IsControlledByGame() )
		{
			if ( environment )
			{
				if ( !stationary )
					environment->RemoveDirtyStaticBody( body );
				else if ( !IsAsleep() )
					environment->AddDirtyStaticBody( body );
			}

			body->SetType( stationary ? RnBodyType::Static :
				kinematic ? RnBodyType::Kinematic : RnBodyType::Dynamic, true );
		}

		if ( !(hints & 2) )
			layer = motionDisabled ? 1 : (hints & 1) ? 4 : 2;
	}

	ForShapes( body, [&]( RnShape* s )
	{
		s->SetFilter( filters[collisions ? layer : 3] );
	} );

	UpdateMassProperties();
}

void CPhysicsObject::SetCollisionHints( unsigned flags )
{
	hints = flags;
	UpdateLayer();
}

unsigned CPhysicsObject::GetCollisionHints() const
{
	return hints;
}

void* CPhysicsObject::GetPredictedInterface() const
{
	return nullptr;
}

void CPhysicsObject::SetUseAlternateGravity( bool )
{
}

void CPhysicsObject::SetSphereRadius( float )
{
}

bool CPhysicsObject::IsSphere() const
{
	return body->shapes.next != &body->shapes &&
		static_cast<RnShape*>(body->shapes.next)->type == RnShapeType::Sphere;
}

void CPhysicsObject::UpdateEnvironment( CPhysicsEnvironment* env )
{
	environment = env;
	world = env ? &env->world : body->world;
}

void CPhysicsObject::SyncWith( IPhysicsObject* other )
{
	if ( collisions != other->IsCollisionEnabled() )
		EnableCollisions( other->IsCollisionEnabled() );

	if ( IsGravityEnabled() != other->IsGravityEnabled() )
		EnableGravity( other->IsGravityEnabled() );

	if ( dragEnabled != other->IsDragEnabled() )
		EnableDrag( other->IsDragEnabled() );

	if ( IsMotionEnabled() != other->IsMotionEnabled() )
		EnableMotion( other->IsMotionEnabled() );
}

void CPhysicsObject::UpdateMaterialProperties()
{
	surfacedata_t* data = s_SurfaceProps.GetSurfaceData( material );
	surfacephysicsparams_t& p = data->physics;
	ForShapes( body, [&]( RnShape* s )
	{
		s->SetMaterial( {RnDefaultMaterial.density, p.friction, p.elasticity} );
	} );

	density = p.density;
	surfaceMaterial = data->game.material;
}

void CPhysicsObject::SetMaterialIndex( int index )
{
	index = std::max( 0, index );
	if ( index == material )
		return;

	material = index;
	UpdateMaterialProperties();
	if ( shadow )
		shadow->ObjectMaterialChanged( index );
}

float CPhysicsObject::GetMaterialDensity() const
{
	return density;
}

void CPhysicsObject::CalculateBuoyancy()
{
	buoyancy = volume
		? mass / (std::max(5.f, volume) * RnGeometryMath::CubicMetresPerCubicInch) / density
		: 1;
}

void CPhysicsObject::CalculateLocalInertia()
{
	inertia = unitInertia * mass;
	if ( inertiaLimit )
	{
		float minimum = inertiaLimit * inertia.Length();
		inertia = inertia.Max( {minimum,minimum,minimum} );
	}

	inertia = VRnMath::Bounded(inertia);
}

void CPhysicsObject::UpdateMassProperties()
{
	inverseInertia = {1/inertia.x, 1/inertia.y, 1/inertia.z};
	invMass = mass ? 1/mass : 0;
	if ( fixed )
		return;

	body->RebuildMass();
	RnVector3 i = VRnMath::Bounded( inertia * SquareMetresToSquareInches );
	body->SetLocalMassProperties( {mass, {{i.x,0,0, 0,i.y,0, 0,0,i.z}}, center} );
	RecomputeDragBases();
}

void CPhysicsObject::SetMass( float value )
{
	value = std::min(50000.f, std::max(0.f,value));
	if ( mass != value )
	{
		inertia = VRnMath::Bounded( inertia * (invMass * value) );
		mass = value;
		UpdateMassProperties();
	}

	CalculateBuoyancy();
}

void CPhysicsObject::SetMassCenterOverride( const Vector& value )
{
	overrideCenter = true;
	center = SourceToVrn::Unitless(value);
	UpdateMassProperties();
}

void CPhysicsObject::SetInertiaInMetres( RnVector3 value )
{
	inertia = value;
	UpdateMassProperties();
}

void CPhysicsObject::BecomeHinged( int axis )
{
	if ( axis < 0 || axis > 2 )
		return;

	if ( IsMoveable() && (!hingeApplied || !hinged || hingeAxis != axis) )
	{
		float scale = 50000 / mass;
		if ( axis != 0 )
			inertia.x *= scale;

		if ( axis != 1 )
			inertia.y *= scale;

		if ( axis != 2 )
			inertia.z *= scale;

		UpdateMassProperties();
		hingeApplied = true;
	}

	hingeAxis = axis;
	hinged = true;
}

void CPhysicsObject::RemoveHinged()
{
	hinged = hingeApplied = false;
	CalculateLocalInertia();
	UpdateMassProperties();
}

void CPhysicsObject::SetDamping( const float* speed, const float* rot )
{
	if ( fixed )
		return;

	if ( speed )
		body->linearDamping = *speed;

	if ( rot )
		body->angularDamping = *rot;
}

void CPhysicsObject::GetDamping( float* speed, float* rot ) const
{
	if ( speed )
		*speed = fixed ? 0 : body->linearDamping;

	if ( rot )
		*rot = fixed ? 0 : body->angularDamping;
}

void CPhysicsObject::SetDragCoefficient( float* linear, float* angular )
{
	if ( linear )
		drag = *linear;

	if ( angular )
		angularDrag = *angular;

	EnableDrag( drag || angularDrag );
}

void CPhysicsObject::RecomputeDragBases()
{
	if ( fixed || !collide )
		return;

	RnBounds3 bounds = collide->ComputeLocalBounds();
	RnVector3 d = bounds.mins.Exceeds( bounds.maxs )
		? RnVector3{}
		: (bounds.maxs - bounds.mins) * InchesToMetres;

	RnVector3 a = collide->areas;
	dragBasis = RnVector3{d.y*d.z*a.x, d.x*d.z*a.y, d.x*d.y*a.z} * invMass;
	auto axis = []( float x, float y, float z, float ay, float az, float inv )
	{
		float yy = y*y, zz = z*z;
		float faceZ = (0.5 * yy * yy * x + yy / 3 * x*x*x + zz*x*yy) * inv;
		float faceY = (0.5 * zz * zz * x + zz / 3 * x*x*x + yy*x*zz) * inv;
		return az * faceZ + ay * faceY;
	};

	RnVector3 h = d * 0.5f;
	angularBasis = {
		axis(h.x,h.y,h.z,a.y,a.z,inverseInertia.x),
		axis(h.y,h.z,h.x,a.z,a.x,inverseInertia.y),
		axis(h.z,h.x,h.y,a.x,a.y,inverseInertia.z)
	};
}

float CPhysicsObject::GetLinearDragInDirection( const RnVector3& dir ) const
{
	return body->transform.InverseRotate( dir ).Abs().Dot( dragBasis.Abs() ) * drag;
}

float CPhysicsObject::GetAngularDragInDirection( const RnVector3& dir ) const
{
	return dir.Abs().Dot( angularBasis.Abs() ) * angularDrag;
}

void CPhysicsObject::SaveInterpolationPose( unsigned tick )
{
	startPose = {body->worldMassCenter, body->transform.orientation};
	startTick = tick;
}

void CPhysicsObject::SaveInterpolationEndPose()
{
	endPose = {body->worldMassCenter, body->transform.orientation};
	endTick = startTick;
}

void CPhysicsObject::GetInterpolatedPose( RnVector3* position, RnQuaternion* orientation ) const
{
	*position = body->transform.position;
	*orientation = body->transform.orientation;

	if ( !startTick
		|| startTick != endTick
		|| !environment
		|| startTick != environment->interpolationTick )
	{
		return;
	}

	float t = environment->GetInterpolationFraction();
	if ( t >= 1 )
		return;

	RnVector3 p = endPose.position, c = body->worldMassCenter;
	RnQuaternion a = startPose.orientation, b = endPose.orientation, q = *orientation;

	if ( p.x != c.x
		|| p.y != c.y
		|| p.z != c.z
		|| b.x != q.x
		|| b.y != q.y
		|| b.z != q.z
		|| b.w != q.w )
	{
		return;
	}

	float s = a.Dot( b ) < 0 ? t-1 : 1-t;
	q = {s*a.x+t*b.x, s*a.y+t*b.y, s*a.z+t*b.z, s*a.w+t*b.w};
	float n = q.LengthSquared();
	if ( n > RnGeometryMath::ZeroThreshold )
	{
		float length = std::sqrt(n);
		q = {q.x/length, q.y/length, q.z/length, q.w/length};
	}
	else
	{
		q = {};
	}

	*orientation = q;
	*position = startPose.position.Lerp( p, t ) - q.Rotate( body->localMassCenter );
}

void CPhysicsObject::SetPosition( const Vector& p, const QAngle& a, bool teleport )
{
	if ( shadow )
		UpdateShadow( p, a, false, 0 );

	RnQuaternion q = SourceToVrn::Angle(a);
	body->SetPosition( SourceToVrn::Unitless(p), true );
	body->SetOrientation( q, true );
	if ( teleport || fixed )
		previous = {SourceToVrn::Unitless(p),q};
}

void CPhysicsObject::SetPositionMatrix( const matrix3x4_t& matrix, bool teleport )
{
	Vector p;
	QAngle a;
	MatrixAngles( matrix, a, p );
	SetPosition( p, a, teleport );
}

void CPhysicsObject::GetPosition( Vector* p, QAngle* a ) const
{
	RnTransform pose;
	GetInterpolatedPose( &pose.position, &pose.orientation );
	if ( p )
		*p = VrnToSource::Unitless(pose.position);

	if ( a )
		VrnToSource::Angle( pose.orientation, *a );
}

void CPhysicsObject::GetPositionMatrix( matrix3x4_t* matrix ) const
{
	Vector p;
	QAngle a;
	GetPosition( &p, &a );
	AngleMatrix( a, p, *matrix );
}

void CPhysicsObject::LocalToWorld( Vector* out, const Vector& in ) const
{
	matrix3x4_t m;
	GetPositionMatrix( &m );
	VectorTransform( in, m, *out );
}

void CPhysicsObject::WorldToLocal( Vector* out, const Vector& in ) const
{
	matrix3x4_t m;
	GetPositionMatrix( &m );
	VectorITransform( in, m, *out );
}

void CPhysicsObject::LocalToWorldVector( Vector* out, const Vector& in ) const
{
	matrix3x4_t m;
	GetPositionMatrix( &m );
	VectorRotate( in, m, *out );
}

void CPhysicsObject::WorldToLocalVector( Vector* out, const Vector& in ) const
{
	matrix3x4_t m;
	GetPositionMatrix( &m );
	VectorIRotate( in, m, *out );
}

void CPhysicsObject::AddToPosition( RnVector3 delta )
{
	body->SetPosition( GetPosition() + delta, false );
}

void CPhysicsObject::SetPosition( const Vector& p )
{
	body->SetPosition( SourceToVrn::Unitless(p), false );
}

RnVector3 CPhysicsObject::GetPosition()
{
	return body->transform.position;
}

RnVector3 CPhysicsObject::GetVelocity()
{
	return body->linearVelocity;
}

void CPhysicsObject::ClampVelocity()
{
	if ( shadow || !environment || !vrn_object_clamp_velocities.GetBool() )
		return;

	physics_performanceparams_t& p = environment->performance;
	auto limit = [&]( RnVector3& v, float maximum )
	{
		if ( v.LengthSquared() > maximum*maximum )
			StoreVelocity( body, v, v * (maximum/v.Length()) );
	};

	limit( body->linearVelocity, p.maxVelocity );
	limit( body->angularVelocity, p.maxAngularVelocity*SourceToVrn::RadiansPerDegree );
}

void CPhysicsObject::SetVelocity( const Vector* v, const AngularImpulse* w )
{
	if ( v )
		StoreVelocity( body, body->linearVelocity, SourceToVrn::Unitless(*v) );

	if ( w )
	{
		StoreVelocity( body, body->angularVelocity, body->transform.orientation.Rotate( SourceToVrn::Unitless(*w) * SourceToVrn::RadiansPerDegree ) );
	}

	ClampVelocity();
}

void CPhysicsObject::AddVelocity( const Vector* v, const AngularImpulse* w )
{
	if ( !IsMoveable() )
		return;

	if ( v )
		StoreVelocity( body, body->linearVelocity, body->linearVelocity + SourceToVrn::Unitless(*v) );

	if ( w )
	{
		RnVector3 delta = body->transform.orientation.Rotate( SourceToVrn::Unitless(*w) * SourceToVrn::RadiansPerDegree );
		StoreVelocity( body, body->angularVelocity, body->angularVelocity + delta );
	}

	ClampVelocity();
}

void CPhysicsObject::GetVelocity( Vector* v, AngularImpulse* w ) const
{
	if ( v )
		*v = VrnToSource::Unitless(useSavedVelocity ? savedLinear : body->linearVelocity);

	if ( w )
	{
		RnVector3 angular = useSavedVelocity ? savedAngular : body->angularVelocity;
		*w = VrnToSource::Unitless( body->transform.InverseRotate( angular ) * VrnToSource::DegreesPerRadian );
	}
}

void CPhysicsObject::GetVelocityAtPoint( const Vector& p, Vector* out ) const
{
	RnVector3 r = body->transform.InverseTransformPoint( SourceToVrn::Unitless(p) ) - body->localMassCenter;

	*out = VrnToSource::Unitless( body->linearVelocity + body->angularVelocity.Cross( body->transform.orientation.Rotate( r ) ) );
}

void CPhysicsObject::GetImplicitVelocity( Vector* v, AngularImpulse* w ) const
{
	if ( v )
		*v = VrnToSource::Unitless(implicitLinear);

	if ( w )
		*w = VrnToSource::Unitless(implicitAngular);
}

void CPhysicsObject::PostSimulation( float dt )
{
	ClampVelocity();
	implicitLinear = (GetPosition() - previous.position) * (1/dt);
	implicitAngular = RnGeometryMath::RotationDelta(previous.orientation,body->transform.orientation) / dt * VrnToSource::DegreesPerRadian;

	previous = body->transform;
	lastLinear = body->linearVelocity;
	lastAngular = body->angularVelocity;
}

float CPhysicsObject::GetEnergy() const
{
	RnVector3 v = body->linearVelocity;
	RnVector3 w = body->transform.InverseRotate( body->angularVelocity );
	RnMat3 i = body->GetLocalMassProperties().inertia;
	return (0.5f * mass) * v.LengthSquared() + 0.5f * (i.elements[0]*w.x*w.x + i.elements[4]*w.y*w.y + i.elements[8]*w.z*w.z);
}

static void Impulse( RnBody* b, RnVector3 force, RnVector3 torque )
{
	if ( b->type != RnBodyType::Dynamic
		|| !(force.LengthSquared() > 0 || torque.LengthSquared() > 0) )
	{
		return;
	}

	b->WakeUp();
	if ( b->asleep )
		return;

	b->linearVelocity += force * b->inverseMass;
	b->angularVelocity += b->inverseInertia * torque;
}

void CPhysicsObject::ApplyForceCenter( const Vector& force )
{
	if ( !IsMoveable() )
		return;

	Impulse( body, SourceToVrn::Unitless(force), {} );
	ClampVelocity();
}

void CPhysicsObject::ApplyForceOffset( const Vector& force, const Vector& p )
{
	if ( !IsMoveable() )
		return;

	Impulse( body, SourceToVrn::Unitless(force), (SourceToVrn::Unitless(p) - body->worldMassCenter).Cross( SourceToVrn::Unitless(force) ) );
	ClampVelocity();
}

void CPhysicsObject::ApplyTorqueCenter( const AngularImpulse& torque )
{
	if ( !IsMoveable() )
		return;

	Impulse( body, {}, SourceToVrn::Unitless(torque) * SourceToVrn::RadiansPerDegree * MetresToInches * MetresToInches );

	ClampVelocity();
}

void CPhysicsObject::CalculateForceOffset( const Vector& f, const Vector& p, Vector* linear, AngularImpulse* angular ) const
{
	RnVector3 torque = (SourceToVrn::Unitless(p) - body->worldMassCenter).Cross( SourceToVrn::Unitless(f) );
	if ( linear )
		*linear = f;

	if ( angular )
	{
		*angular = VrnToSource::Unitless( body->transform.InverseRotate( torque ) * VrnToSource::DegreesPerRadian * InchesToMetres * InchesToMetres );
	}
}

void CPhysicsObject::CalculateVelocityOffset( const Vector& f, const Vector& p, Vector* linear, AngularImpulse* angular ) const
{
	RnVector3 force = SourceToVrn::Unitless(f);
	if ( linear )
		*linear = VrnToSource::Unitless( force * invMass );

	if ( angular )
	{
		RnVector3 torque = (SourceToVrn::Unitless(p) - body->worldMassCenter).Cross( force );
		RnVector3 local = body->transform.InverseRotate( torque );
		*angular = VrnToSource::Unitless( body->localInertia * local * VrnToSource::DegreesPerRadian );
	}
}

void CPhysicsObject::BecomeTrigger()
{
	if ( trigger )
		return;

	EnableDrag(false);
	EnableGravity(false);
	ForShapes( body, []( RnShape* s )
	{
		s->SetSensor(true);
	} );

	trigger = true;
	if ( environment )
		environment->contactListener.RemoveTouchCounts(this);
}

void CPhysicsObject::RemoveTrigger()
{
	if ( !trigger )
		return;

	ForShapes( body, []( RnShape* s )
	{
		s->SetSensor(false);
	} );

	trigger = false;
	if ( environment )
		environment->contactListener.RemoveTouchCounts(this);
}

bool CPhysicsObject::GetContactPoint( Vector* point, IPhysicsObject** other ) const
{
	CPhysicsFrictionSnapshot snapshot(body);
	if ( !snapshot.IsValid() )
		return false;

	if ( point )
		snapshot.GetContactPoint( *point );

	if ( other )
		*other = snapshot.GetObject(1);

	return true;
}

void CPhysicsObject::RecheckCollisionFilter()
{
	if ( callbacks & 0x400 )
		return;

	callbacks |= 0x800;
	RecheckContactPoints(true);
	callbacks &= ~0x800;
}

void CPhysicsObject::RecheckContactPoints( bool touch )
{
	if ( touch )
	{
		ForShapes( body, [&]( RnShape* s )
		{
			world->broadphase->TouchProxy(s->proxy);
		} );
	}

	std::vector<RnContact*> remove;

	for ( RnContactEdge* edge = body->contacts; edge; edge = edge->next )
	{
		CPhysicsObject* other = ObjectFromBody(edge->other);
		if ( !other || other->trigger )
			continue;

		if ( environment ? environment->contactListener.ShouldCollide(body,edge->other)
		                 : !((callbacks | other->callbacks) & 0x400) )
		{
			continue;
		}

		if ( !VectorContains( remove, edge->contact ) )
			remove.push_back(edge->contact);
	}

	for ( RnContact* contact : remove )
		world->RemoveContact( contact, true );
}

void CPhysicsObject::SetShadow( float speed, float angular, bool move, bool rotate )
{
	if ( shadow )
	{
		shadow->MaxSpeed( speed, angular );
		return;
	}

	gravityDisabled = false;
	if ( environment )
		shadow = environment->CreateShadowController(this,move,rotate);

	if ( shadow )
		shadow->MaxSpeed( speed, angular );

	RecheckCollisionFilter();
}

void CPhysicsObject::UpdateShadow( const Vector& p, const QAngle& a, bool disable, float offset )
{
	if ( !shadow )
		return;

	if ( disable != gravityDisabled )
	{
		gravityDisabled = disable;
		if ( shadow->AllowsTranslation() )
			EnableGravity(!disable);
	}

	shadow->Update( p, a, offset );
}

int CPhysicsObject::GetShadowPosition( Vector* p, QAngle* a ) const
{
	if ( p )
		*p = VrnToSource::Unitless(body->transform.position);

	if ( a )
		VrnToSource::Angle( body->transform.orientation, *a );

	return 1;
}

void CPhysicsObject::SetShadowController( IPhysicsShadowController* value )
{
	shadow = value;
}

void CPhysicsObject::RemoveShadowController()
{
	if ( shadow && environment )
		environment->DestroyShadowController(shadow);

	shadow = nullptr;
}

float CPhysicsObject::ComputeShadowControl( const hlshadowcontrol_params_t& p, float seconds, float dt )
{
	VRnShadowState state;
	ConvertShadowControllerToRubikon(p,state);
	return ComputeShadowController(this,state,seconds,dt);
}

void CPhysicsObject::AddDestroyedListener( IVRnObjectDestroyedListener* listener )
{
	listeners.AddToTail(listener);
}

void CPhysicsObject::RemoveDestroyedListener( IVRnObjectDestroyedListener* listener )
{
	listeners.FindAndRemove(listener);
}

void IVRnListenerAttachment::OnVRnObjectAttached( CPhysicsObject* )
{
}

void IVRnListenerAttachment::OnVRnObjectDetached( CPhysicsObject*, bool )
{
}

void CVRnTrackedObject::OnVRnObjectDestroyed( CPhysicsObject* value )
{
	if ( value != object )
		return;

	object = nullptr;
	if ( attachment )
		attachment->OnVRnObjectDetached(value,true);
}

CVRnTrackedObject::~CVRnTrackedObject()
{
	SetObject(nullptr);
}

void CVRnTrackedObject::SetObject( CPhysicsObject* value )
{
	if ( object == value )
		return;

	if ( object )
	{
		CPhysicsObject* old = object;
		object = nullptr;
		old->RemoveDestroyedListener(this);
		if ( attachment )
			attachment->OnVRnObjectDetached(old,false);
	}

	if ( value )
	{
		object = value;
		value->AddDestroyedListener(this);
		if ( attachment )
			attachment->OnVRnObjectAttached(value);
	}
}

void CVRnTrackedObjectList::OnVRnObjectDestroyed( CPhysicsObject* value )
{
	auto it = std::find(objects.begin(),objects.end(),value);
	if ( it == objects.end() )
		return;

	*it = objects.back();
	objects.pop_back();
	if ( attachment )
		attachment->OnVRnObjectDetached(value,true);
}

CVRnTrackedObjectList::~CVRnTrackedObjectList()
{
	Clear();
}

void CVRnTrackedObjectList::Clear()
{
	std::vector<CPhysicsObject*> detached = std::move(objects);

	for ( CPhysicsObject* object : detached )
	{
		object->RemoveDestroyedListener(this);
		if ( attachment )
			attachment->OnVRnObjectDetached(object,false);
	}
}

void CPhysicsObject::WriteToTemplate( vphysics_save_cphysicsobject_t& s )
{
	s.collide = IsSphere() ? nullptr : collide;
	s.sphereRadius = GetSphereRadius();
	s.isStatic = fixed;
	s.collisionEnabled = collisions;
	s.gravityEnabled = IsGravityEnabled();
	s.dragEnabled = dragEnabled;
	s.motionEnabled = IsMotionEnabled();
	s.isAsleep = IsAsleep();
	s.isTrigger = trigger;
	s.asleepSinceCreation = false;
	s.hasTouchedDynamic = true;
	s.hasShadowController = shadow != nullptr;
	s.collideType = IsSphere() ? 2 : 0;
	s.gameIndex = gameIndex;
	s.hingeAxis = hinged ? hingeAxis+1 : 0;
	s.materialIndex = material;
	s.mass = mass;
	s.rotInertia = GetInertia();
	GetDamping( &s.speedDamping, &s.rotSpeedDamping );
	s.massCenterOverride = overrideCenter ? GetMassCenterLocalSpace() : Vector(0,0,0);
	s.callbacks = callbacks;
	s.gameFlags = gameFlags;
	s.contentsMask = contents;
	s.volume = volume;
	s.dragCoefficient = drag;
	s.angDragCoefficient = angularDrag;
	s.shadow = shadow;
	GetPosition( &s.origin, &s.angles );
	GetVelocity( &s.velocity, &s.angVelocity );
}

void CPhysicsObject::ReadFromTemplate( vphysics_save_cphysicsobject_t& s )
{
	RemoveShadowController();
	name = s.name ? s.name : "NoName";
	fixed = s.isStatic;
	EnableCollisions(s.collisionEnabled);
	EnableGravity(s.gravityEnabled);
	EnableMotion(s.motionEnabled);
	if ( s.isAsleep )
		Sleep();
	else
		Wake();

	if ( s.isTrigger )
		BecomeTrigger();

	gameIndex = s.gameIndex;
	if ( s.hingeAxis > 0 )
		BecomeHinged(s.hingeAxis-1);

	SetMaterialIndex(s.materialIndex);
	SetMass(s.mass);
	SetInertia(s.rotInertia);
	SetDamping(&s.speedDamping,&s.rotSpeedDamping);
	overrideCenter = s.massCenterOverride != vec3_origin;
	center = overrideCenter
		? SourceToVrn::Unitless(s.massCenterOverride)
		: collide ? collide->center
		: RnVector3{};
	UpdateMassProperties();
	callbacks = s.callbacks;
	gameFlags = s.gameFlags;
	contents = s.contentsMask;
	SetDragCoefficient(&s.dragCoefficient,&s.angDragCoefficient);
	EnableDrag(s.dragEnabled);
	SetVelocity(&s.velocity,&s.angVelocity);
}

void CPhysicsObject::SetHullInflation( float amount )
{
	amount = std::max(0.f,amount);
	if ( amount == inflation || !collide || collide->hulls.empty() )
		return;

	std::vector<RnShape*> old;
	ForShapes( body, [&]( RnShape* s )
	{
		if ( s->type == RnShapeType::Hull )
			old.push_back(s);
	} );

	for ( RnShape* s : old )
		body->RemoveShape(s,false);

	for ( RnHull* h : inflatedHulls )
		rnDestroyHull(h);

	inflatedHulls.clear();

	for ( size_t i = 0; i < collide->hulls.size(); ++i )
	{
		RnHull* h = collide->hulls[i];
		if ( amount > 0 )
		{
			if ( RnHull* expanded = InflateHull(h,amount) )
			{
				inflatedHulls.push_back(expanded);
				h = expanded;
			}
		}

		RnHullShape* shape = body->AddHull( h, RnDefaultMaterial, RnDefaultFilter, false );
		if ( !shape )
			continue;

		shape->surfaceMaterials = collide->GetHullMaterials(i);
		if ( trigger )
			shape->SetSensor(true);
	}

	inflation = amount;
	UpdateMaterialProperties();
	UpdateLayer();
}

void CPhysicsObject::OutputDebugInfo() const
{
	Msg( "-----------------\nObject: %s\n", GetName() );
	Msg( "Mass: %.1f (inv %.3f)\n", mass, invMass );

	Vector i = GetInertia(), j = GetInvInertia();
	Msg( "Inertia: %.2f, %.2f, %.2f (inv %.3f, %.3f, %.3f)\n", i.x,i.y,i.z,j.x,j.y,j.z );
	Vector v,w;
	GetVelocity(&v,&w);
	Msg( "Velocity: %.2f, %.2f, %.2f \n", v.x,v.y,v.z );
	Msg( "Ang Velocity: %.2f, %.2f, %.2f \n", w.x,w.y,w.z );

	float d,r;
	GetDamping(&d,&r);
	Msg( "Damping %.2f linear, %.2f angular\n", d,r );
	Msg( "Linear Drag: %.2f, %.2f, %.2f (factor %.2f)\n", dragBasis.x,dragBasis.y,dragBasis.z,drag );

	Msg( "Angular Drag: %.2f, %.2f, %.2f (factor %.2f)\n", angularBasis.x,angularBasis.y,angularBasis.z,angularDrag );

	if ( hinged )
		Msg( "Hinged on %s axis\n", hingeAxis == 0 ? "x" : hingeAxis == 1 ? "y" : "z" );

	Msg( "State: %s, Collision %s, Motion %s, %sFlags %04X (game %04x, index %d)\n",
		IsAsleep() ? "Asleep" : "Awake", collisions ? "Enabled" : "Disabled",
		fixed ? "Static" : motionDisabled ? "Disabled" : "Enabled",
		callbacks & 0x8000 ? "Debug! " : "", callbacks, gameFlags, gameIndex );

	float rho = 0, thickness = 0, friction = 0, elasticity = 0;
	s_SurfaceProps.GetPhysicsProperties(material,&rho,&thickness,&friction,&elasticity);
	const char* prop = s_SurfaceProps.GetPropName(material);
	Msg( "Material: %s : density(%.1f), thickness(%.2f), friction(%.2f), elasticity(%.2f)\n",
		prop ? prop : "NoName", rho, thickness, friction, elasticity );

	if ( collide )
		collide->OutputDebugInfo();
}
