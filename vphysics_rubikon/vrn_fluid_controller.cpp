//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#include "vrn_fluid_controller.h"
#include "vrn_util.h"
#include "vrn_physcollide.h"
#include "rubikon/broadphase.h"
#include "rubikon/geometry.inl"
#include "rubikon/serialize.h"
#include "rubikon/world.h"
#include "tier1/convar.h"
#include <algorithm>

static ConVar vrn_water_enable( "vrn_water_enable", "1", FCVAR_CHEAT );
static ConVar vrn_water_debug( "vrn_water_debug", "0", FCVAR_CHEAT );
static ConVar vrn_water_linear_drag_extra( "vrn_water_linear_drag_extra", "0.2", FCVAR_CHEAT );
static ConVar vrn_water_angular_drag_factor( "vrn_water_angular_drag_factor", "0.11", FCVAR_CHEAT );

void CPhysicsFluidController::SetGameData( void* data )
{
	params.pGameData = data;
}

void* CPhysicsFluidController::GetGameData() const
{
	return params.pGameData;
}

int CPhysicsFluidController::GetContents() const
{
	return params.contents;
}

float CPhysicsFluidController::GetDensity() const
{
	return fluid.object ? fluid.object->GetMaterialDensity() : 0;
}

void CPhysicsFluidController::ClearShapesInFluid()
{
	shapes.clear();
	tracked.Clear();
}

CPhysicsFluidController::CPhysicsFluidController( RnWorld* owner, CPhysicsObject* object, const fluidparams_t* input )
	: world(owner)
	, params(*input)
{
	fluid.SetObject(object);
	matrix3x4_t frame;
	object->GetPositionMatrix(&frame);
	Vector origin, offset;
	MatrixGetColumn(frame,3,origin);
	VectorIRotate(origin,frame,offset);
	VectorIRotate(params.surfacePlane.AsVector3D(),frame,localPlane.normal);
	localPlane.dist = localPlane.normal.LengthSqr()*params.surfacePlane.w - DotProduct(localPlane.normal,offset);

	object->BecomeTrigger();
	object->fluid = this;
}

cplane_t CPhysicsFluidController::GetSurfacePlane() const
{
	cplane_t plane{};
	if ( !fluid.object )
	{
		plane.normal.Init();
		return plane;
	}

	matrix3x4_t frame;
	fluid.object->GetPositionMatrix(&frame);
	Vector origin;
	MatrixGetColumn(frame,3,origin);
	VectorRotate(localPlane.normal,frame,plane.normal);
	plane.dist = DotProduct(plane.normal,origin) + plane.normal.LengthSqr()*localPlane.dist;
	return plane;
}

void CPhysicsFluidController::GetSurfacePlane( Vector* normal, float* distance ) const
{
	cplane_t plane = GetSurfacePlane();
	if ( normal )
		*normal = plane.normal;

	if ( distance )
		*distance = plane.dist;
}

CPhysicsFluidController::~CPhysicsFluidController()
{
	ClearShapesInFluid();
	if ( fluid.object )
	{
		fluid.object->fluid = nullptr;
		fluid.object->RemoveTrigger();
	}
}

void CPhysicsFluidController::WakeAllSleepingObjects()
{
	for ( CPhysicsObject* object : tracked.objects )
		object->Wake();
}

void CPhysicsFluidController::CollectShapesInFluid()
{
	ClearShapesInFluid();
	VRnFluidShapeCollector collector{ {}, &shapes };
	const RnTransform& frame = fluid.object->body->transform;
	for ( RnHull* hull : fluid.object->GetCollide()->hulls )
	{
		RnGeometry geometry{ hull->vertexCount, hull->vertices.Get(), RnGeometryMath::HullRadius };
		world->broadphase->trees[2].CastShape(frame,frame.position,geometry,geometry.ComputeBounds(frame),1,collector);
	}

	std::vector<CPhysicsObject*>& objects = tracked.objects;
	for ( RnShape* shape : shapes )
	{
		CPhysicsObject* object = ObjectFromBody(shape->body);
		if ( !object || VectorContains( objects, object ) )
			continue;

		objects.push_back(object);
		object->AddDestroyedListener(&tracked);
		if ( tracked.attachment )
			tracked.attachment->OnVRnObjectAttached(object);
	}
}

float CPhysicsFluidController::ComputeOrthographicArea( CPhysicsObject* object, const RnVector3& direction )
{
	if ( const CPhysCollide* model = object->GetCollide() )
		return model->ComputeOrthographicArea(direction);

	float area = 0;
	ForShapes(object->body,[&]( RnShape* shape )
	{
		area += shape->ComputeOrthographicArea(direction);
	});

	return area;
}

RnBounds3 CPhysicsFluidController::ComputeLocalBounds( CPhysicsObject* object )
{
	if ( const CPhysCollide* model = object->GetCollide() )
		return model->ComputeLocalBounds();

	RnVector3 max{ FLT_MAX, FLT_MAX, FLT_MAX };
	RnBounds3 bounds{ max, -max };
	ForShapes(object->body,[&]( RnShape* shape )
	{
		bounds = RnGeometryMath::Merge(bounds,shape->ComputeBounds({ {}, {0,0,0,1} }));
	});

	return bounds;
}

void CPhysicsFluidController::CalculateDrag( CPhysicsObject* object, float density, float submerged,
                                            float volume, const RnVector3& center, RnVector3& force, RnVector3& torque )
{
	RnBody* body = object->body;
	RnVector3 offset = body->transform.orientation.Rotate( center - body->localMassCenter );
	RnVector3 velocity = body->linearVelocity + body->angularVelocity.Cross( offset );
	RnVector3 relative = SourceToVrn::Unitless(params.currentVelocity) - velocity;
	RnVector3 direction = relative.UnitOr( {} );
	float fraction = volume > 0 ? std::clamp(submerged/volume,0.f,1.f) : 0;
	float mass = body->inverseMass > 0 ? 1/body->inverseMass : 0;
	float area = direction.LengthSquared() > 0 ?
		ComputeOrthographicArea(object,body->transform.InverseRotate( direction )) : 0;

	float drag = .5f*(vrn_water_linear_drag_extra.GetFloat()+params.damping)*density;
	force = direction * (drag*(fraction*area*relative.LengthSquared()));
	RnBounds3 box = ComputeLocalBounds(object);
	float angular = mass*fraction*vrn_water_angular_drag_factor.GetFloat();
	torque = body->angularVelocity * (-((box.maxs - box.mins).LengthSquared()*angular));
}

float CPhysicsFluidController::GetEffectiveFluidDensityForObject( CPhysicsObject* object )
{
	return GetDensity()*object->GetBuoyancyRatio()*RnGeometryMath::CubicMetresPerCubicInch;
}

RnVector3 CPhysicsFluidController::CalculateBuoyancyForce( CPhysicsObject* object, const RnWaterDisplacement& displaced )
{
	return -world->gravity * displaced.volume * GetEffectiveFluidDensityForObject(object);
}

static void ApplyFluidForce( RnBody* body, RnVector3 center, RnVector3 force )
{
	if ( body->type != RnBodyType::Dynamic || !(force.LengthSquared() > 0) )
		return;

	body->WakeUp();
	if ( body->asleep )
		return;

	RnVector3 offset = body->transform.TransformPoint( center ) - body->worldMassCenter;
	body->force += force;
	body->torque += offset.Cross( force );
}

void CPhysicsFluidController::ApplyForcesToBody( RnBody* body, RnShape* const* group, size_t count )
{
	CPhysicsObject* object = ObjectFromBody(body);
	if ( body->asleep
		|| !object
		|| object->IsStatic()
		|| object->GetShadowController()
		|| !(object->GetCallbackFlags() & CALLBACK_DO_FLUID_SIMULATION) )
	{
		return;
	}

	float density = GetEffectiveFluidDensityForObject(object);
	if ( density == 0 )
		return;

	cplane_t surface = GetSurfacePlane();
	RnTransform& frame = body->transform;
	RnVector3 normal = frame.InverseRotate( SourceToVrn::Unitless(surface.normal) );
	RnPlane3 plane{ normal, surface.dist + frame.InverseRotate( -frame.position ).Dot( normal ) };
	RnVector3 weighted{};
	float submerged = 0;
	for ( size_t i = 0; i < count; ++i )
	{
		RnWaterDisplacement d = group[i]->ComputeWaterDisplacement(plane);
		if ( !(d.volume > 0) )
			continue;

		if ( vrn_water_debug.GetBool() )
		{
			Msg("displacement.Volume: %g | totalVolume: %g | displacement.Center: %g %g %g\n",
			    d.volume,group[i]->ComputeVolume(),d.center.x,d.center.y,d.center.z);
		}

		ApplyFluidForce(body,d.center,CalculateBuoyancyForce(object,d));
		weighted += d.center * d.volume;
		submerged += d.volume;
	}

	if ( !(submerged > 0) )
		return;

	float volume = 0;
	ForShapes(body,[&]( RnShape* shape )
	{
		volume += shape->ComputeVolume();
	});

	RnVector3 center = weighted / submerged, force, torque;
	CalculateDrag(object,density,submerged,volume,center,force,torque);
	ApplyFluidForce(body,center,force);
	if ( body->type == RnBodyType::Dynamic && torque.LengthSquared() > 0 )
	{
		body->WakeUp();
		if ( !body->asleep )
			body->torque += torque;
	}
}

void CPhysicsFluidController::ApplyForcesToShapesInFluid()
{
	std::sort(shapes.begin(),shapes.end(),[]( RnShape* a, RnShape* b )
	{
		return std::less<RnBody*>{}(a->body,b->body);
	});

	for ( size_t first = 0; first < shapes.size(); )
	{
		RnBody* body = shapes[first]->body;
		size_t end = first + 1;
		while ( end < shapes.size() && shapes[end]->body == body )
			++end;

		ApplyForcesToBody(body,shapes.data()+first,end-first);
		first = end;
	}
}

void CPhysicsFluidController::OnPreSimulate( float )
{
	if ( vrn_water_enable.GetBool() && fluid.object )
	{
		CollectShapesInFluid();
		ApplyForcesToShapesInFluid();
	}
}

int CPhysicsFluidController::GetPriority() const
{
	return 1600;
}
