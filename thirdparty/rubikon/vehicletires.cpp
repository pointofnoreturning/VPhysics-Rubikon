//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#include "rubikon/vehicletires.h"
#include "rubikon/vehicle.h"
#include "rubikon/vehiclebodies.h"
#include "rubikon/wheelcontact.h"
#include "rubikon/body.h"
#include "rubikon/shape.h"
#include "rubikon/rnmath.inl"
#include <algorithm>
#include <cfloat>
#include <cmath>

static float Squared( float x )
{
	return x*x;
}
static RnVector3 Pair( const RnVector3* axes, const float* values )
{
	return axes[0] * values[0] + axes[1] * values[1];
}

static void ApplyTire( const RnWheelContactConstraint& c, RnVector3* velocities, const float* change )
{
	RnVector3* wheel = velocities + 2*c.wheel;
	RnVector3* other = velocities + 2*c.other;
	RnVector3 force = Pair( c.tangents, change );
	wheel[0] = wheel[0] + force * c.wheelInvMass;
	other[0] = other[0] - force * c.otherInvMass;
	for ( int i = 0; i < 2; ++i )
	{
		wheel[1] += c.wheelAngular[i] * change[i];
		other[1] += c.otherAngular[i] * change[i];
	}
}

float RnVehicleTireModelParams::CalcEffectiveFrictionCoeff( float slip ) const
{
	if ( slip <= peakSlip )
	{
		float t = slip/peakSlip;
		return slip*slope / ( ( slope*peakSlip/peak + t - 2 )*t + 1 );
	}

	if ( slip > slidingSlip )
		return sliding;

	float k = slope/peakSlip * Squared( peak/(peakSlip*slope) );
	float pivot = (peak - sliding)/((slidingSlip - peakSlip)*k) + peakSlip;

	if ( slip < pivot )
		return peak - Squared( slip - peakSlip )*k;

	return sliding + (pivot - peakSlip)*k/(slidingSlip - pivot)*Squared( slidingSlip - slip );
}

bool RnVehicleTireModelParams::IsValid() const
{
	return slope > 0 && peakSlip > 0 && slidingSlip > peakSlip && peak > 0 && sliding >= 0 && peak >= sliding;
}

void RnVehicleTireModelParams::GetFrictionCurve( int count, float* samples ) const
{
	float step = count > 1 ? slidingSlip / (count-1) : 0;

	for ( int i = 0; i < count; ++i )
		samples[i] = CalcEffectiveFrictionCoeff( i * step );
}

void RnVehicleTire::UpdateNormalizingFactors()
{
	float x = lateral.peak/lateral.slope, y = longitudinal.peak/longitudinal.slope;
	float sum = lateral.peakSlip + longitudinal.peakSlip;
	lateralScale = lateral.peakSlip/sum + x/(x+y);
	longitudinalScale = longitudinal.peakSlip/sum + y/(x+y);
}

void RnVehicleTire::CalcCombinedSlipFriction( float side, float speed, float spin, float& x, float& y, float& normalized ) const
{
	float eps = 0.0001f;
	float sx = -side/(lateralScale*std::abs(spin) + eps);
	float sy = (spin - speed)/(longitudinalScale*std::abs(spin) + eps);
	float slip = std::sqrt( sx*sx + sy*sy ) + eps;
	float u = sx/slip, v = sy/slip;
	auto mix = [&]( float a, float b ) { return std::sqrt( Squared(a*u) + Squared(b*v) ); };
	RnVehicleTireModelParams curve{
		mix( lateral.peak, longitudinal.peak ), mix( lateral.sliding, longitudinal.sliding ),
		mix( lateral.peakSlip/lateralScale, longitudinal.peakSlip/longitudinalScale ),
		mix( lateral.slidingSlip/lateralScale, longitudinal.slidingSlip/longitudinalScale ),
		mix( lateral.slope*lateralScale, longitudinal.slope*longitudinalScale )
	};
	float mu = curve.CalcEffectiveFrictionCoeff( slip );
	x = u*mu;
	y = v*mu;

	if ( slip - eps <= eps )
		normalized = 0;
	else if ( slip > curve.peakSlip && curve.slidingSlip > curve.peakSlip )
		normalized = 1 + (slip - curve.peakSlip)/(curve.slidingSlip - curve.peakSlip);
	else
		normalized = slip/curve.peakSlip;
}

RnVehicleTires::RnVehicleTires( RnVehicleDesc const& desc, RnVehicleBodies const& bodies )
{
	blendStart = desc.blendStart;
	blendEnd = desc.blendEnd;
	minPitch = std::cos( desc.contactAngle );
	sideFriction = desc.sideFriction;
	forwardScale = desc.forwardScale;
	lateralScale = desc.lateralScale;
	sideForwardScale = desc.sideForwardScale;
	sideLateralScale = desc.sideLateralScale;

	for ( int i = 0; i < bodies.GetWheelCount(); ++i )
	{
		RnVehicleTire& t = tires.emplace_back();
		t.radius = bodies.GetWheelRadius(i);
		t.lateral = desc.wheels[i].lateral;
		t.longitudinal = desc.wheels[i].longitudinal;
		t.frictionScale = t.fluidFriction = t.pendingFriction = 1;
		t.rollingSum[0] = t.rollingSum[1] = t.surfaceFriction = 1;
		t.material.friction = t.material.scale = 1;
		t.UpdateNormalizingFactors();
	}
}

RnVehicleTires::~RnVehicleTires()
{
}

bool RnVehicleTires::IsWheelInContact( int i ) const
{
	return tires[i].normalImpulse > 0;
}

float RnVehicleTires::GetWheelRadius( int i ) const
{
	return tires[i].radius;
}

float RnVehicleTires::GetWheelRollingFrictionBlend( int i ) const
{
	return tires[i].blend;
}

float RnVehicleTires::GetWheelLateralSlip( int i ) const
{
	return tires[i].accumulatedSlip[0];
}

float RnVehicleTires::GetWheelLongitudinalSlip( int i ) const
{
	return tires[i].accumulatedSlip[1];
}

float RnVehicleTires::GetWheelNormalizedCombinedSlip( int i ) const
{
	return tires[i].accumulatedSlip[2];
}

float RnVehicleTires::GetWheelLateralPeakSlip( int i ) const
{
	return tires[i].lateral.peakSlip;
}

float RnVehicleTires::GetWheelLateralFullSlidingSlip( int i ) const
{
	return tires[i].lateral.slidingSlip;
}

float RnVehicleTires::GetWheelLongitudinalPeakSlip( int i ) const
{
	return tires[i].longitudinal.peakSlip;
}

float RnVehicleTires::GetWheelLongitudinalFullSlidingSlip( int i ) const
{
	return tires[i].longitudinal.slidingSlip;
}

float RnVehicleTires::GetWheelLateralEffectiveFrictionCoeff( int i ) const
{
	return tires[i].rollingSum[0];
}

float RnVehicleTires::GetWheelLongitudinalEffectiveFrictionCoeff( int i ) const
{
	return tires[i].rollingSum[1];
}

float RnVehicleTires::GetWheelCurMaxLateralFrictionForce( int i ) const
{
	return tires[i].staticSum[0];
}

float RnVehicleTires::GetWheelCurMaxLongitudinalFrictionForce( int i ) const
{
	return tires[i].staticSum[1];
}

float RnVehicleTires::GetWheelOtherSurfaceFrictionCoeff( int i ) const
{
	return tires[i].surfaceFriction;
}

void RnVehicleTires::GetWheelLateralFrictionCurve( int i, int count, float* samples ) const
{
	tires[i].lateral.GetFrictionCurve( count, samples );
}

void RnVehicleTires::GetWheelLongitudinalFrictionCurve( int i, int count, float* samples ) const
{
	tires[i].longitudinal.GetFrictionCurve( count, samples );
}

void RnVehicleTires::GetWheelAverageContactProperties( int i, RnVehicleBodies const& bodies, RnVector3& point, RnVector3& normal, RnVector3& velocity ) const
{
	const RnBody* wheel = bodies.GetWheelBody(i);
	point = normal = velocity = {};
	int count = 0;

	for ( RnContactEdge* e = wheel->contacts; e; e = e->next )
	{
		const RnContact* c = e->contact;

		if ( c->shapes[0]->IsSensor() || c->shapes[1]->IsSensor() )
			continue;

		for ( RnManifold* m = c->manifolds.first; m != c->manifolds.last; ++m )
		{
			if ( c->type == RnContactType::Wheel &&
			     static_cast<const RnWheelContact*>(c)->IsManifoldCulled( int(m-c->manifolds.first) ) )
				continue;
			// Each loaded manifold contributes once, regardless of point count.
			for ( int i = 0; i < m->pointCount; ++i )
			{
				if ( m->points[i].normalImpulse <= 0 )
					continue;

				bool first = c->bodies[0] == wheel;
				const RnBody* ground = c->bodies[first];
				RnVector3 arm = m->worldPoint - ground->worldMassCenter;
				point += m->worldPoint;
				normal = first ? normal - m->normal : normal + m->normal;
				velocity += (ground->linearVelocity + ground->angularVelocity.Cross( arm ));
				++count;
				break;
			}
		}
	}

	if ( count == 0 )
	{
		normal = bodies.GetChassisUp();
		point = bodies.GetWheelCenter(i) - normal * bodies.GetWheelRadius(i);
		return;
	}

	point /= count;
	normal = normal.LengthSquared() > RnGeometryMath::ZeroThresholdUpper
		? normal.Unit()
		: bodies.GetChassisUp();
	velocity /= count;
}

float RnVehicleTires::GetSmallestWheelContactPlanePitch() const
{
	float pitch = FLT_MAX;

	for ( const RnVehicleTire& t : tires )
		if ( std::abs(t.pitch) < std::abs(pitch) )
			pitch = t.pitch;

	return pitch == FLT_MAX ? 0 : pitch;
}

void RnVehicleTires::SetWheelFrictionScale( int i, float scale )
{
	tires[i].frictionScale = std::max( 0.0f, scale );
}

void RnVehicleTires::SetWheelContactMaterialOverride( int i, RnVehicleSurfaceMaterial const& material )
{
	tires[i].overrideMaterial = true;
	tires[i].material = material;
}

void RnVehicleTires::ClearWheelContactMaterialOverride( int i )
{
	tires[i].overrideMaterial = false;
}

const RnVehicleSurfaceMaterial* RnVehicleTires::GetWheelContactMaterialOverride( int i ) const
{
	return tires[i].overrideMaterial ? &tires[i].material : nullptr;
}

unsigned int RnVehicleTires::GetWheelInFluidType( int i ) const
{
	return tires[i].fluidType;
}

float RnVehicleTires::GetFractionOfWheelSubmerged( int i ) const
{
	return tires[i].submerged;
}

float RnVehicleTires::GetWheelFluidFrictionScale( int i ) const
{
	return tires[i].fluidFriction;
}

float RnVehicleTires::GetWheelFluidDrag( int i ) const
{
	return tires[i].fluidDrag;
}

void RnVehicleTires::ModifyPendingWheelFluidState( int i, unsigned int type, float fraction, float frictionScale, float drag )
{
	RnVehicleTire& t = tires[i];

	if ( fraction > t.pendingSubmerged )
	{
		t.pendingType = type;
		t.pendingSubmerged = fraction;
	}

	t.pendingFriction *= frictionScale;
	t.pendingDrag += drag;
}

void RnVehicleTires::ModifyContactNormal( const RnVehicleBodies& bodies, int i, const RnVector3& point, RnVector3& n ) const
{
	RnVector3 left = bodies.GetWheelLeft( i );
	left.z = 0;
	left = left.Unit();
	RnVector3 forward = left.Cross( {0,0,1} ).Unit();
	RnVector3 heading = bodies.GetChassisForward();
	heading.z = 0;

	if ( n.z > 0 && n.Dot( heading ) < 0 )
	{
		float height = (point - bodies.GetWheelCenter(i)).Dot( bodies.GetChassisUp() );
		bool side = n.z < minPitch && height > -0.1f*bodies.GetWheelRadius(i);
		float x = side ? sideForwardScale : forwardScale;
		float y = side ? sideLateralScale : lateralScale;
		n -= forward * (1-x) * forward.Dot( n );
		n -= left * (1-y) * left.Dot( n );
	}

	if ( n.z < 0 )
		n.z = -0.001f;

	n = n.Unit();
}

void RnVehicleTires::ModifyContactLeverArm( const RnVehicleBodies& bodies, int i, const RnVector3& normal, RnVector3& arm ) const
{
	RnVector3 axis = bodies.GetWheelLeft( i ).Cross( normal ).Unit();
	arm -= axis * arm.Dot( axis );
}

void RnVehicleTires::WarmstartTireFrictionConstraint( const RnWheelContactConstraint& c, RnVector3* velocities )
{
	ApplyTire( c, velocities, c.impulses );

	RnVector3& v = velocities[2*c.wheel];
	v += Pair(c.tangents, c.dragImpulses) * c.wheelInvMass;
}

void RnVehicleTires::GetContactProperties( const RnVehicleTire& tire, bool first, const RnWheelContact* contact, const RnManifold& m, float* friction, float* drag ) const
{
	for ( int i = 0; i < m.pointCount; ++i )
	{
		friction[i] = tire.overrideMaterial
			? tire.material.friction*tire.material.scale
			: contact->shapes[first]->GetFriction();

		drag[i] = tire.overrideMaterial ? tire.material.drag : 0;
	}
}

void RnVehicleTires::LoadTireFrictionConstraint( const RnVehicleBodies& bodies, const RnWheelContact* contact, const RnManifold& m, const RnWheelManifoldExtraData& e, const RnVector3* velocities, RnWheelContactConstraint& c )
{
	bool first = c.wheel == c.indexA;
	const RnVehicleTire& t = tires[c.wheelIndex];
	const RnBody* wheel = contact->bodies[!first];
	const RnBody* other = contact->bodies[first];
	bool side = (first ? -e.originalNormal.z : e.originalNormal.z) < minPitch;
	float scale = t.fluidFriction*t.frictionScale*(side ? sideFriction : 1);
	c.blend = side ? 0 : t.blend;
	c.axle = bodies.GetWheelLeft( c.wheelIndex );
	c.radius = t.radius;
	c.wheelInvMass = wheel->inverseMass;
	c.otherInvMass = other->inverseMass;
	c.wheelArm = m.worldPoint - wheel->worldMassCenter;
	c.otherArm = m.worldPoint - other->worldMassCenter;

	for ( int i = 0; i < 2; ++i )
	{
		c.tangents[i] = m.tangents[i];
		c.impulses[i] = m.tangentImpulses[i];
		c.dragImpulses[i] = e.dragImpulses[i];
		RnVector3 a = c.wheelArm.Cross( c.tangents[i] ), b = c.otherArm.Cross( c.tangents[i] );
		c.wheelAngular[i] = wheel->inverseInertia * a;
		c.otherAngular[i] = -(other->inverseInertia * b);
		float k = a.Dot( c.wheelAngular[i] ) - b.Dot( c.otherAngular[i] ) + (c.wheelInvMass + c.otherInvMass);
		c.mass[i] = k > 0 ? 1/k : 0;
	}

	RnVector3 omega = t.angularVelocity - c.axle * t.angularVelocity.Dot( c.axle );
	RnVector3 relative = t.velocity + omega.Cross( c.wheelArm ) - (other->linearVelocity + other->angularVelocity.Cross( c.otherArm ));

	float x = relative.Dot( c.tangents[0] ), y = relative.Dot( c.tangents[1] );
	float spin = velocities[2*c.wheel+1].Dot( c.axle )*c.radius;
	t.CalcCombinedSlipFriction( x, y, spin, c.rollingFriction[0], c.rollingFriction[1], c.slip[2] );
	c.rollingFriction[0] *= scale;
	c.rollingFriction[1] *= scale;
	c.staticFriction[0] = t.lateral.peak*scale;
	c.staticFriction[1] = t.longitudinal.peak*scale;
	GetContactProperties( t, first, contact, m, c.friction, c.drag );

	for ( int i = 0; i < m.pointCount; ++i )
		c.drag[i] = ( c.drag[i] + t.fluidDrag ) / 2960;

	if ( c.blend == 0 )
	{
		c.slip[0] = c.slip[1] = c.slip[2] = 0;
	}
	else
	{
		c.slip[0] = -x/(std::abs(spin) + 0.0001f);
		c.slip[1] = (spin-y)/(std::abs(spin) + 0.0001f);
	}
}

void RnVehicleTires::SolveTireDrag( RnWheelContactConstraint& c, RnVector3* velocities )
{
	float drag = 0;

	for ( int i = 0; i < c.pointCount; ++i )
		drag += c.drag[i]*c.points[i].impulse;

	float mass = drag/(c.wheelInvMass*drag + 1);
	RnVector3& v = velocities[2*c.wheel];
	float change[2];

	for ( int i = 0; i < 2; ++i )
	{
		float old = c.dragImpulses[i];
		c.dragImpulses[i] = -( v.Dot( c.tangents[i] ) - old*c.wheelInvMass )*mass;
		change[i] = c.dragImpulses[i] - old;
	}

	v += Pair( c.tangents, change ) * c.wheelInvMass;
}

void RnVehicleTires::SolveTireFrictionConstraint( RnWheelContactConstraint& c, RnVector3* velocities )
{
	const RnVector3* w = velocities + 2*c.wheel;
	const RnVector3* b = velocities + 2*c.other;
	float spin = w[1].Dot( c.axle );
	RnVector3 omega = w[1] - c.axle * spin;
	RnVector3 ground = b[0] + b[1].Cross( c.otherArm );
	RnVector3 rolling = w[0] + omega.Cross( c.wheelArm ) - ground;
	RnVector3 full = w[0] + w[1].Cross( c.wheelArm ) - ground;
	float change[2];

	for ( int i = 0; i < 2; ++i )
	{
		float limit = 0, target = 0;

		for ( int j = 0; j < c.pointCount; ++j )
		{
			float load = c.points[j].impulse*c.friction[j];
			limit += c.staticFriction[i]*load;
			target += c.rollingFriction[i]*load;
		}

		limit *= 1-c.blend;
		target *= c.blend;
		float lo = std::min( target, 0.f ) - limit, hi = std::max( target, 0.f ) + limit;
		float speed = rolling.Dot( c.tangents[i] );

		if ( i == 1 )
			speed = (speed - c.radius*spin)*c.blend + full.Dot( c.tangents[i] )*(1-c.blend);

		float old = c.impulses[i];
		c.impulses[i] = std::max( lo, std::min( old - speed*c.mass[i], hi ) );
		change[i] = c.impulses[i] - old;
	}

	ApplyTire( c, velocities, change );
	SolveTireDrag( c, velocities );
}

void RnVehicleTires::SaveTireFrictionConstraint( const RnVehicleBodies& bodies, const RnWheelContactConstraint& c, RnManifold& m, RnWheelManifoldExtraData& e )
{
	RnVehicleTire& t = tires[c.wheelIndex];

	for ( int i = 0; i < 2; ++i )
	{
		m.tangentImpulses[i] = c.impulses[i];
		e.dragImpulses[i] = c.dragImpulses[i];
	}

	float load = 0;

	for ( int i = 0; i < c.pointCount; ++i )
	{
		load += c.points[i].impulse;
		float weighted = c.friction[i]*c.points[i].impulse;
		t.surfaceFriction += weighted;

		for ( int j = 0; j < 2; ++j )
		{
			t.rollingSum[j] += c.rollingFriction[j]*weighted;
			t.staticSum[j] += c.staticFriction[j]*weighted;
		}
	}

	t.normalImpulse += load;

	for ( int i = 0; i < 3; ++i )
		t.accumulatedSlip[i] += c.slip[i]*load;

	RnVector3 forward = bodies.GetChassisForward();
	forward.z = 0;
	RnVector3 n = c.wheel == c.indexA ? -e.originalNormal : e.originalNormal;
	float pitch = std::atan2( forward.Unit().Dot( n ), n.z );

	if ( std::abs( t.pitch ) > std::abs( pitch ) )
		t.pitch = pitch;
}

void RnVehicleTires::OnPreSolve( RnVehicleBodies const& bodies )
{
	solving = true;

	for ( int i = 0; i < int(tires.size()); ++i )
	{
		RnVehicleTire& t = tires[i];
		float speed = std::abs( bodies.GetWheelSpinAngularVelocity(i) );
		t.blend = blendEnd > blendStart ? std::clamp( (speed-blendStart)/(blendEnd-blendStart), 0.0f, 1.0f )
		                                 : float(speed > blendStart);
		t.velocity = bodies.GetWheelBody(i)->linearVelocity;
		t.angularVelocity = bodies.GetWheelBody(i)->angularVelocity;
		t.fluidType = t.pendingType;
		t.submerged = t.pendingSubmerged;
		t.fluidFriction = t.pendingFriction;
		t.fluidDrag = t.pendingDrag;

		for ( float& slip : t.accumulatedSlip )
			slip = 0;

		t.rollingSum[0] = t.rollingSum[1] = t.surfaceFriction = 0;
		t.staticSum[0] = t.staticSum[1] = t.normalImpulse = 0;
		t.pitch = FLT_MAX;
	}
}

void RnVehicleTires::OnPostSolve( float dt )
{
	for ( RnVehicleTire& t : tires )
	{
		t.pendingType = 0;
		t.pendingSubmerged = t.pendingDrag = 0;
		t.pendingFriction = 1;

		if ( t.normalImpulse <= 0 )
			continue;

		float scale = 1 / t.normalImpulse;

		for ( float& slip : t.accumulatedSlip )
			slip *= scale;

		for ( float& coeff : t.rollingSum )
			coeff *= scale;

		t.surfaceFriction *= scale;

		for ( float& force : t.staticSum )
			force *= 1 / dt;
	}

	solving = false;
}
