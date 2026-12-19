//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#include "vrn_vehicle_system_wheels.h"
#include "vrn_environment.h"
#include "vrn_surfaceprops.h"
#include "vrn_util.h"
#include "rubikon/body.h"
#include "rubikon/rnmath.inl"
#include "rubikon/vehicle.h"
#include "rubikon/wheeljoint.h"
#include "vrn_physics.h"
#include "rubikon/wheelcontact.h"
#include "engine/ivdebugoverlay.h"
#include "tier1/convar.h"
#include <cfloat>
#include <algorithm>
#include <cmath>
#include <cstring>

static ConVar vrn_vehicle_wheel_debug( "vrn_vehicle_wheel_debug", "0", FCVAR_CHEAT );
static ConVar vrn_vehicle_wheel_debug_penetration( "vrn_vehicle_wheel_debug_penetration", "0.5", FCVAR_CHEAT );
static ConVar vrn_vehicle_wheel_cast_fraction( "vrn_vehicle_wheel_cast_fraction", "0.25", FCVAR_CHEAT,
	"Speculative contact distance of wheels as a fraction of the wheel radius. Applies to newly created vehicles." );
static ConVar vrn_vehicle_dump_clutch_on_overspeed( "vrn_vehicle_dump_clutch_on_overspeed", "1", FCVAR_CHEAT );
static ConVar vrn_vehicle_enable_extra_gravity( "vrn_vehicle_enable_extra_gravity", "1", FCVAR_CHEAT,
	"Applies to newly created vehicles." );
static ConVar vrn_vehicle_enable_powerslide( "vrn_vehicle_enable_powerslide", "1", FCVAR_CHEAT );
static ConVar vrn_vehicle_fast_turn_factor( "vrn_vehicle_fast_turn_factor", "1", FCVAR_CHEAT );
static ConVar vrn_vehicle_airborne_suspension_scale( "vrn_vehicle_airborne_suspension_scale", "0.1", FCVAR_CHEAT );
static ConVar vrn_vehicle_highcentered_thrust_scale( "vrn_vehicle_highcentered_thrust_scale", "0", FCVAR_CHEAT,
	"Applies to newly created vehicles." );
static ConVar vrn_vehicle_straightening_yaw_damping( "vrn_vehicle_straightening_yaw_damping", "0", FCVAR_CHEAT,
	"Applies to newly created vehicles." );
static ConVar vrn_vehicle_tire_peak_friction( "vrn_vehicle_tire_peak_friction", "1.0", FCVAR_CHEAT,
	"Tire friction coefficient scale at peak slip. Applies to newly created vehicles." );
static ConVar vrn_vehicle_tire_sliding_friction( "vrn_vehicle_tire_sliding_friction", "1.0", FCVAR_CHEAT,
	"Tire friction coefficient scale when fully sliding. Applies to newly created vehicles." );
static ConVar vrn_vehicle_tire_peak_slip( "vrn_vehicle_tire_peak_slip", "0.05", FCVAR_CHEAT,
	"Tire slip at peak friction. Applies to newly created vehicles." );
static ConVar vrn_vehicle_tire_sliding_slip( "vrn_vehicle_tire_sliding_slip", "0.15", FCVAR_CHEAT,
	"Tire slip at which the tire is fully sliding. Applies to newly created vehicles." );
static ConVar vrn_vehicle_powerslide_lateral_offset( "vrn_vehicle_powerslide_lateral_offset", "40.0", FCVAR_CHEAT );
static ConVar vrn_vehicle_powerslide_longitudinal_offset( "vrn_vehicle_powerslide_longitudinal_offset", "80.0", FCVAR_CHEAT );
static ConVar vrn_vehicle_handbrake_torque( "vrn_vehicle_handbrake_torque", "1000000000", FCVAR_CHEAT );

CPhysicsObject* VRnVehicleSystemWheels::GetWheel( int index ) const
{
	return index >= 0 && index < count ? wheels[index].object : nullptr;
}

float VRnVehicleSystemWheels::GetBodySpeed() const
{
	if ( !body )
		return 0;

	RnVector3 forward = body->body->transform.orientation.Rotate( {0,1,0} );
	return body->body->linearVelocity.Dot( forward );
}

void VRnVehicleSystemWheels::SetWheelTorque( int index, float torque )
{
	if ( GetWheel(index) )
		wheels[index].torque = torque;
}

void VRnVehicleSystemWheels::SetWheelBrakeTorque( int index, float torque )
{
	if ( GetWheel(index) )
		wheels[index].brakeTorque = torque;
}

void VRnVehicleSystemWheels::SetHandbrake( bool enabled )
{
	handbrake = enabled;
}

void VRnVehicleSystemWheels::SetPowerslide( float left, float right )
{
	powerslide[0] = left;
	powerslide[1] = right;
}

void VRnVehicleSystemWheels::UpdateBooster( float dt )
{
	if ( boostDelay > 0 )
		boostDelay -= dt;

	if ( boostTime > 0 && (boostTime -= dt) <= 0 )
		boostForce = 0;
}

void VRnVehicleSystemWheels::SetSpringLength( int index, float length )
{
}

void VRnVehicleSystemWheels::SetWheelFriction( int index, float friction )
{
}

void VRnVehicleSystemWheels::Shutdown()
{
	if ( body && body->body->GetGravityScale() != 0 )
		body->body->SetGravityScale(1,false);

	world->RemoveJoint(vehicle);
	vehicle = nullptr;
	for ( VRnWheelState& w : wheels )
	{
		world->RemoveJoint(w.joint);
		w.object = nullptr;
		w.joint = nullptr;
	}

	body = nullptr;
}

VRnVehicleSystemWheels::~VRnVehicleSystemWheels()
{
	Shutdown();
}

bool VRnVehicleSystemWheels::IsWheelInContact( int index ) const
{
	return vehicle && GetWheel(index) && vehicle->IsWheelInContact(index);
}

float VRnVehicleSystemWheels::GetWheelAngularVelocity( int index ) const
{
	if ( !vehicle || !GetWheel(index) || (!wheels[index].torque && !wheels[index].brakeTorque) )
		return 0;

	return vehicle->GetWheelSpinAngularVelocity(index);
}

void VRnVehicleSystemWheels::GetDebugData( vehicle_debugcarsystem_t& data ) const
{
	std::memset(&data,0,sizeof(data));
}

void VRnVehicleSystemWheels::DoSteering( float angle, bool analog )
{
	if ( vehicle && angle != steering )
	{
		float delta = angle-steering;
		steering = angle;
		float factor = vrn_vehicle_fast_turn_factor.GetFloat();
		if ( factor != 0
			&& wheelbase > 0
			&& std::fabs(delta) < M_PI
			&& body->body->type != RnBodyType::Static )
		{
			RnBody& chassis = *body->body;
			RnVector3 up = chassis.transform.orientation.Rotate( {0,0,1} );
			chassis.angularVelocity -= up * (delta*GetBodySpeed()/wheelbase*factor);
		}

		vehicle->SetSteeringAngle(-angle);
	}
}

void VRnVehicleSystemWheels::ActivateBooster( float force, float duration, float delay )
{
	if ( boostDelay > 0 || (boostForce != 0 && force != 0) )
		return;

	if ( force != 0 )
	{
		Vector gravity;
		environment->GetGravity(&gravity);
		boostForce = gravity.Length()*force;
	}

	boostTime = duration;
	boostDelay = duration+delay;
}

void VRnVehicleSystemWheels::ConfigureSuspension( VRnVehicleSystemWheels::VRnWheelState& wheel )
{
	VRnVehicleSystemWheels::VRnWheelState& w = wheel;
	float omega = w.stiffness > 0 && w.effectiveMass > 0
		? std::sqrt(w.stiffness/w.effectiveMass)
		: 0;
	float damping = w.compressing ? w.compressionDamping : w.damping;
	w.joint->SetSuspensionFrequency((omega/RnGeometryMath::Pi)*0.5f);
	w.joint->SetSuspensionDampingRatio(omega > 0
		? std::max(0.0001f,damping/(w.effectiveMass*(omega+omega)))
		: 0);
}

float VRnVehicleSystemWheels::GetSuspensionCompression( VRnVehicleSystemWheels::VRnWheelState const& wheel ) const
{
	return wheel.joint->GetSuspensionOffset()+wheel.joint->GetSuspensionHeightOffset();
}

float VRnVehicleSystemWheels::GetSuspensionVelocity( VRnVehicleSystemWheels::VRnWheelState const& wheel ) const
{
	const RnBody& chassis = *body->body;
	const RnBody& tire = *wheel.object->body;
	RnVector3 arm = tire.worldMassCenter - chassis.worldMassCenter;
	RnVector3 velocity = chassis.linearVelocity + chassis.angularVelocity.Cross( arm );
	return (tire.linearVelocity - velocity).Dot( chassis.transform.orientation.Rotate( {0,0,1} ) );
}

void VRnVehicleSystemWheels::UpdateDrivetrain()
{
	float throttle = 0, scale = 0, brake = 0;
	for ( int i = 0; i < axleCount; ++i )
	{
		float drive = 0, stop = 0;
		for ( int j = 0; j < wheelsPerAxle; ++j )
		{
			VRnWheelState& w = wheels[i*wheelsPerAxle+j];
			drive += w.torque;
			stop += std::fabs(w.brakeTorque);
		}

		drive /= wheelsPerAxle;
		if ( limits[i].drive > 0 && std::fabs(drive)/limits[i].drive > scale )
		{
			scale = std::fabs(drive)/limits[i].drive;
			throttle = drive > 0 ? 1 : -1;
		}

		if ( limits[i].brake > 0 )
			brake = std::max(brake,stop/wheelsPerAxle/limits[i].brake);
	}

	vehicle->SetThrottle(throttle);
	vehicle->SetDriveTorqueScale(scale);
	vehicle->SetBrake(std::min(brake*0.25f,1.f));
	vehicle->SetHandbrake(handbrake ? 1 : 0);
}

void VRnVehicleSystemWheels::UpdateClutch()
{
	if ( handbrake || !vrn_vehicle_dump_clutch_on_overspeed.GetBool() )
		return;

	for ( int i = 0; i < count; ++i )
	{
		if ( wheels[i].joint && std::fabs(vehicle->GetWheelSpinAngularVelocity(i)) > wheels[i].maxSpin )
		{
			wheels[i].joint->SetSpinMotorMaxTorque(0);
		}
	}
}

void VRnVehicleSystemWheels::ApplyBodyForces( float dt )
{
	RnBody& chassis = *body->body;
	if ( chassis.type != RnBodyType::Dynamic || chassis.asleep )
		return;

	RnQuaternion orientation = chassis.transform.orientation;

	auto apply = [&]( RnVector3 impulse, RnVector3 arm = {} )
	{
		if ( impulse.LengthSquared() > 0 )
		{
			chassis.linearVelocity += impulse * chassis.inverseMass;
			chassis.angularVelocity += chassis.inverseInertia * arm.Cross( impulse );
		}
	};

	if ( (powerslide[0] || powerslide[1]) && vrn_vehicle_enable_powerslide.GetBool() )
	{
		float x = -vrn_vehicle_powerslide_lateral_offset.GetFloat();
		float y = vrn_vehicle_powerslide_longitudinal_offset.GetFloat();
		RnVector3 left = orientation.Rotate( {-1,0,0} );
		for ( int i = 0; i < 2; ++i )
		{
			// Apply the impulse at a world point measured from the mass center.
			RnVector3 point = chassis.worldMassCenter + orientation.Rotate( {x,i ? -y : y,0} );
			apply(left * (powerslide[i]*mass*dt),point - chassis.worldMassCenter);
		}
	}

	if ( boostForce != 0 )
	{
		apply(orientation.Rotate( {0,1,0} ) * (boostForce*mass*dt));
		RnVector3 gravity = environment->alternateGravity;
		if ( gravity.LengthSquared() > RnGeometryMath::ZeroThreshold )
			apply(gravity * (-mass*dt));
	}
}

void VRnVehicleSystemWheels::OnPreSimulate( float dt )
{
	if ( !vehicle )
		return;

	for ( int i = 0; i < count; ++i )
	{
		VRnWheelState& w = wheels[i];
		if ( w.joint && w.damping != w.compressionDamping )
		{
			bool compressing = GetSuspensionVelocity(w) >= 0;
			if ( compressing != w.compressing )
			{
				w.compressing = compressing;
				ConfigureSuspension(w);
			}
		}
	}

	for ( int i = 0; i < count; ++i )
		wheels[i].inContact = vehicle->IsWheelInContact(i);

	UpdateDrivetrain();
	vehicle->OnPreSolve(dt);
	UpdateClutch();
	if ( !body->body->asleep )
		ApplyBodyForces(dt);
}

Vector VRnVehicleSystemWheels::GetBodyAxis( int index ) const
{
	matrix3x4_t transform;
	body->GetPositionMatrix(&transform);
	Vector axis;
	MatrixGetColumn(transform,index,axis);
	return axis;
}

Vector VRnVehicleSystemWheels::LocalToWorld( Vector const& point ) const
{
	Vector position;
	body->LocalToWorld(&position,point);
	return position;
}

void VRnVehicleSystemWheels::DrawDebug() const
{
	IVDebugOverlay* overlay = s_Physics.GetDebugOverlay();
	if ( !vehicle || !overlay )
		return;

	Vector up = GetBodyAxis(2);
	for ( int i = 0; i < count; ++i )
	{
		const VRnWheelState& w = wheels[i];
		Vector center = VrnToSource::Unitless(vehicle->GetWheelCenter(i));
		QAngle angles;
		VrnToSource::Angle(vehicle->GetWheelPlaneOrientation(i),angles);
		float radius = vehicle->GetWheelRadius(i);
		Vector extent(radius,radius,radius);
		bool touching = vehicle->IsWheelInContact(i);
		overlay->AddBoxOverlay(center,-extent,extent,angles,touching ? 0 : 255,touching ? 255 : 0,handbrake ? 255 : 0,64,0);

		Vector anchor = LocalToWorld(w.position);
		Vector rest = anchor - up*w.joint->GetSuspensionHeightOffset();
		overlay->AddLineOverlay(anchor,center,255,255,0,true,0);
		overlay->AddLineOverlay(rest-Vector(2,0,0),rest+Vector(2,0,0),0,255,255,true,0);
	}
}

void VRnVehicleSystemWheels::CreateWheel( int index, VRnVehicleSystemDesc const& desc )
{
	VRnWheelState& w = wheels[index];
	w.object = desc.wheels[index];
	w.position = desc.positions[index];
	w.axle = index/wheelsPerAxle;
	const vehicle_axleparams_t& axle = desc.params->axles[w.axle];
	w.radius = axle.wheels.radius;
	const vehicle_engineparams_t& engine = desc.params->engine;
	float radius = desc.params->axles[(index >> 1) & 1].wheels.radius;
	w.maxSpin = radius > 0 ? std::max(engine.maxSpeed,engine.boostMaxSpeed)/radius : 0;
	w.stiffness = axle.suspension.springConstant*mass;
	w.damping = axle.suspension.springDamping*mass;
	w.compressionDamping = axle.suspension.springDampingCompression*mass;
	w.maxForce = MetresToInches*axle.suspension.maxBodyForce*mass;
	Vector anchor;
	body->LocalToWorld(&anchor,w.position);
	RnQuaternion orientation = body->body->transform.orientation;
	RnVector3 left = orientation.Rotate( {-1,0,0} );
	RnVector3 axis = orientation.Rotate( {0,0,1} );
	w.joint = world->AddWheelJoint(body->body,w.object->body,SourceToVrn::Unitless(anchor),
		left,axis,false);

	if ( !w.joint )
		return;

	auto angularInverseMass = [&]( const RnBody& b )
	{
		RnVector3 moment = (SourceToVrn::Unitless(anchor) - b.worldMassCenter).Cross( axis );
		return moment.Dot( b.inverseInertia * moment );
	};

	float inverseMass = body->body->inverseMass + w.object->body->inverseMass;
	inverseMass += angularInverseMass(*body->body);
	inverseMass += angularInverseMass(*w.object->body);
	w.effectiveMass = inverseMass > 0 ? 1/inverseMass : 0;
	float offset = axle.wheels.springAdditionalLength;
	w.joint->SetSuspensionHeightOffset(offset);
	w.joint->SetSuspensionLimit({-(std::fabs(offset)+w.radius),w.radius});
	w.joint->EnableSuspensionLimit(true);
	ConfigureSuspension(w);
}

void VRnVehicleSystemWheels::DebugWheelContacts()
{
	IVDebugOverlay* overlay = s_Physics.GetDebugOverlay();
	for ( int i = 0; i < count; ++i )
	{
		VRnWheelState& w = wheels[i];
		if ( !w.object || !w.object->body )
			continue;

		RnBody* tire = w.object->body;
		int total = 0, culled = 0, otherType = -1;
		float minimum = FLT_MAX;
		for ( RnContactEdge* edge = tire->contacts; edge; edge = edge->next )
		{
			if ( edge->contact->type != RnContactType::Wheel )
				continue;

			RnWheelContact& contact = *static_cast<RnWheelContact*>(edge->contact);
			bool first = tire == contact.bodies[0];
			float sign = first ? -1.f : 1.f;
			float margin = 0;
			for ( RnShape* shape : contact.shapes )
			{
				if ( int(shape->type) > 1 )
					margin += RnGeometryMath::HullRadius;
			}

			for ( int j = 0; j < contact.manifolds.Count(); ++j )
			{
				RnManifold& m = contact.manifolds[j];
				if ( !m.pointCount )
					continue;

				bool hidden = contact.IsManifoldCulled(j);
				++total;
				culled += hidden;
				for ( int k = 0; k < m.pointCount; ++k )
				{
					RnManifoldPoint& p = m.points[k];
					RnVector3 a = contact.bodies[0]->transform.TransformPoint( p.localPointA );
					RnVector3 b = contact.bodies[1]->transform.TransformPoint( p.localPointB );
					float separation = (b - a).Dot( m.normal )-margin;
					if ( !hidden && separation < minimum )
					{
						minimum = separation;
						otherType = int(contact.shapes[first ? 1 : 0]->type);
					}

					if ( overlay )
					{
						Vector start = VrnToSource::Unitless(first ? b : a);
						Vector original = VrnToSource::Unitless(contact.extra[j].originalNormal);
						Vector normal = VrnToSource::Unitless(m.normal);
						overlay->AddLineOverlay(start,start+original*(12*sign),128,128,128,true,0);
						int red = separation < -RnGeometryMath::LinearSlop ? 255 : 0;
						int blue = separation > RnGeometryMath::LinearSlop ? 255 : 0;
						int green = red || blue ? 0 : 255;
						if ( hidden )
							red = green = blue = 64;

						overlay->AddLineOverlay(start,start+normal*(16*sign),red,green,blue,true,0);
						overlay->AddTextOverlay(start,0.f,"%.2f",separation);
					}
				}
			}
		}

		bool active = total > culled;
		if ( !active )
			minimum = 0;

		if ( overlay )
		{
			Vector pos;
			w.object->GetPosition(&pos,nullptr);
			pos.z += w.radius+8;
			overlay->AddTextOverlay(pos,0.f,"W%d manifolds:%d culled:%d sep:%.2f%s",
				i,total,culled,minimum,IsWheelInContact(i) ? " [contact]" : "");
		}

		if ( active && minimum < -vrn_vehicle_wheel_debug_penetration.GetFloat() )
		{
			Msg("[VRn Vehicle] Wheel %d penetrating %.2f in (manifolds %d, culled %d, other shape type %d, suspension offset %.2f)\n",
				i,-minimum,total,culled,otherType,w.joint ? w.joint->GetSuspensionOffset() : 0.f);
		}

		if ( !active && w.hadManifolds )
		{
			Msg("[VRn Vehicle] Wheel %d lost all contacts (last separation %.2f in, %d culled manifolds)\n",
				i,w.lastSeparation,culled);
		}

		w.hadManifolds = active;
		w.lastSeparation = minimum;
	}
}

void VRnVehicleSystemWheels::OnPostSimulate( float dt )
{
	if ( !vehicle )
		return;

	vehicle->OnPostSolve(dt);
	if ( vrn_vehicle_wheel_debug.GetBool() )
		DrawDebug();

	if ( vrn_vehicle_wheel_debug.GetInt() > 1 )
		DebugWheelContacts();
}

bool VRnVehicleSystemWheels::GetWheelContactPoint( int index, Vector* point, int* material ) const
{
	if ( point )
		point->Init();

	if ( material )
		*material = 0;

	CPhysicsObject* wheel = GetWheel(index);
	if ( !wheel )
		return false;

	if ( point )
		wheel->GetPosition(point,nullptr);

	if ( !IsWheelInContact(index) )
		return false;

	if ( point )
	{
		RnVector3 position, normal;
		vehicle->GetWheelAverageContactProperties(index,position,normal);
		*point = VrnToSource::Unitless(position);
	}

	if ( !material )
		return true;

	float strongest = -1;
	RnBody* other = nullptr;
	for ( RnContactEdge* edge = wheel->body->contacts; edge; edge = edge->next )
	{
		RnContact* c = edge->contact;
		if ( c->shapes[0]->IsSensor() || c->shapes[1]->IsSensor() )
			continue;

		for ( int j = 0; j < c->manifolds.Count(); ++j )
		{
			RnManifold& m = c->manifolds[j];
			if ( !m.pointCount
				|| (c->type == RnContactType::Wheel && static_cast<RnWheelContact*>(c)->IsManifoldCulled(j)) )
			{
				continue;
			}

			for ( int k = 0; k < m.pointCount; ++k )
			{
				if ( m.points[k].normalImpulse > strongest )
				{
					strongest = m.points[k].normalImpulse;
					other = edge->other;
				}
			}
		}
	}

	CPhysicsObject* object = ObjectFromBody(other);
	*material = object ? object->GetMaterialIndex() : 0;
	return true;
}

void VRnVehicleSystemWheels::OnWheelMaterialChanged( int index )
{
	if ( vehicle && GetWheel(index) )
	{
		float friction = 1;
		s_SurfaceProps.GetPhysicsProperties(GetWheel(index)->GetMaterialIndex(),nullptr,nullptr,&friction,nullptr);

		vehicle->SetWheelFrictionScale(index,friction);
	}
}

VRnVehicleSystemWheels::VRnVehicleSystemWheels( VRnVehicleSystemDesc const& source )
{
	environment = source.environment;
	world = &environment->world;
	body = source.body;
	count = source.wheelCount;
	axleCount = source.axleCount;
	wheelsPerAxle = source.wheelsPerAxle;
	mass = source.bodyMass;
	if ( count <= 0
		|| wheelsPerAxle <= 0
		|| wheelsPerAxle > VEHICLE_MAX_WHEEL_COUNT
		|| axleCount*wheelsPerAxle != count )
	{
		return;
	}

	const vehicleparams_t& params = *source.params;
	RnVehicleDesc desc;
	desc.chassis = body->body;
	counterTorqueFactor = params.body.counterTorqueFactor;
	tiltForceHeight = params.body.tiltForceHeight;
	body->GetDamping(&desc.linearDamping,&desc.angularDamping);
	desc.axes = 3;
	desc.lowSpeedTorqueScale = 1;
	desc.gravityScale = 1 + params.body.addGravity;
	desc.castFraction = std::max(0.f,vrn_vehicle_wheel_cast_fraction.GetFloat());
	desc.thrustScale = vrn_vehicle_highcentered_thrust_scale.GetFloat();
	desc.yawDamping = vrn_vehicle_straightening_yaw_damping.GetFloat();
	desc.yawSteeringThreshold = 0.25f;
	desc.contactAngle = 1.2863f;
	desc.downforcePosition = 0.85f;
	desc.steeringFriction = 0.1f;
	desc.blendStart = 3;
	desc.blendEnd = 15;
	const float totalMass = mass + source.totalWheelMass;
	desc.topSpeedKmh = std::max(params.engine.maxSpeed,params.engine.boostMaxSpeed)*InchesToMetres*3.6f;
	desc.reverseSpeedKmh = desc.topSpeedKmh;
	const vehicle_steeringparams_t& s = params.steering;
	float angle = std::max({s.degreesSlow,s.degreesFast,s.degreesBoost});
	desc.maxSteeringAngle = DEG2RAD(angle > 0 ? angle : 45.f);
	float sum = 0;
	for ( int i = 0; i < axleCount; ++i )
		sum += params.axles[i].torqueFactor;

	for ( int i = 0; i < axleCount; ++i )
	{
		const vehicle_axleparams_t& axle = params.axles[i];
		limits[i].drive = (sum > 0 ? 1/sum : 1)*axle.torqueFactor*axle.wheels.radius;
		limits[i].brake = totalMass*(0.5f*source.gravityLength)*axle.brakeFactor*axle.wheels.radius;
		RnVehicleDesc::Axle config;
		const float scale = wheelsPerAxle*RnGeometryMath::SquareMetresPerSquareInch;
		config.forwardTorque = config.reverseTorque = limits[i].drive*scale;
		config.brakeTorque = 4*limits[i].brake*scale;
		config.maxHandbrakeTorque = vrn_vehicle_handbrake_torque.GetFloat()*scale;
		config.steered = i == 0;
		for ( int j = 0; j < wheelsPerAxle; ++j )
		{
			int k = i*wheelsPerAxle+j;
			if ( !source.wheels[k] || source.wheels[k] == body )
				return;

			CreateWheel(k,source);
			if ( !wheels[k].joint )
				return;

			config.indices.PushBack(k);
			RnVehicleDesc::Wheel wheel;
			float peak = vrn_vehicle_tire_peak_friction.GetFloat();
			float slip = vrn_vehicle_tire_peak_slip.GetFloat();
			wheel.lateral = wheel.longitudinal = {peak,vrn_vehicle_tire_sliding_friction.GetFloat(),
				slip,vrn_vehicle_tire_sliding_slip.GetFloat(),2*peak/slip};

			wheel.body = wheels[k].object->body;
			wheel.joint = wheels[k].joint;
			wheel.linearDamping = axle.wheels.damping;
			wheel.angularDamping = axle.wheels.rotdamping;
			desc.wheels.PushBack(wheel);
		}

		desc.axles.PushBack(config);
	}

	if ( count >= 4 )
		wheelbase = std::fabs(wheels[0].position.y-wheels[2].position.y);

	if ( desc.IsValid() )
		vehicle = world->AddVehicle(desc);

	if ( vehicle )
	{
		vehicle->SetDrivetrainLimitedTopSpeed(std::max(params.engine.maxSpeed,params.engine.boostMaxSpeed));
		for ( int i = 0; i < count; ++i )
		{
			wheels[i].joint->SetSuspensionRestLoad(0);
			OnWheelMaterialChanged(i);
		}

		steering = -1;
		DoSteering(0,false);
	}
}

bool VRnVehicleSystemWheels::IsValid() const
{
	return vehicle != nullptr;
}

bool VRnVehicleSystemWheels::WantsGravityFirst() const
{
	return false;
}

int VRnVehicleSystemWheels::GetWheelCount() const
{
	return count;
}

void VRnVehicleSystemWheels::UpdateThrottle( float throttle )
{
}

float VRnVehicleSystemWheels::GetBoosterDelay() const
{
	return boostDelay;
}

float VRnVehicleSystemWheels::GetBoosterTimeToGo() const
{
	return boostTime;
}
