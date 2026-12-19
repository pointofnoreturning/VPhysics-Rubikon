//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#include "rubikon/vehiclesuspension.h"
#include "rubikon/body.h"
#include "rubikon/wheeljoint.h"
#include "rubikon/rnmath.inl"
#include "rubikon/vehicle.h"
#include <algorithm>
#include <cfloat>
#include <cmath>

RnVehicleSuspension::~RnVehicleSuspension()
{
}

float RnVehicleSuspension::GetWheelTravelFromMidpoint( int i, RnVehicleBodies const& bodies ) const
{
	if ( i < 0 || i >= int(wheels.size()) || !bodies.GetWheelBody(i) )
		return 0;

	RnVector3 delta = bodies.GetWheelBody(i)->transform.position - bodies.chassis->transform.position;
	return wheels[i].midpoint - delta.Dot( bodies.GetChassisUp() );
}

float RnVehicleSuspension::GetWheelMaxTravel( int i ) const
{
	return i >= 0 && i < int(wheels.size()) ? wheels[i].maxTravel : 0;
}

float RnVehicleSuspension::GetWheelCastDistAsFractionOfRadius() const
{
	return castFraction;
}

void RnVehicleSuspension::SetWheelSpringPreloadForce( int i, float preload )
{
	if ( i >= 0 && i < int(wheels.size()) )
		wheels[i].joint->SetSuspensionRestLoad( wheels[i].restLoad - preload );
}

void RnVehicleSuspension::ConfigureRestLoads( RnVehicleDesc const&, RnVehicleBodies const& bodies )
{
	if ( wheels.empty() )
		return;

	float front = 0, rear = 0;
	int nf = 0, nr = 0;

	for ( const RnVehicleSuspension::Wheel& w : wheels )
	{
		if ( w.forward >= 0 )
		{
			front += w.forward;
			++nf;
		}
		else
		{
			rear += w.forward;
			++nr;
		}
	}

	float weight = bodies.GetChassisWeight();
	float frontLoad = weight / wheels.size(), rearLoad = frontLoad;

	if ( nf && nr )
	{
		front /= nf;
		rear /= nr;
		float rearWeight = front / (front-rear) * weight;
		frontLoad = (weight-rearWeight) / nf;
		rearLoad = rearWeight / nr;
	}

	for ( RnVehicleSuspension::Wheel& w : wheels )
	{
		w.restLoad = w.forward >= 0 ? frontLoad : rearLoad;
		w.joint->SetSuspensionRestLoad( w.restLoad );
	}
}

RnVehicleSuspension::RnVehicleSuspension( RnVehicleDesc const& desc, RnVehicleBodies const& bodies )
{
	castFraction = desc.castFraction;
	const RnBody* chassis = bodies.GetChassisBody();

	for ( const RnVehicleDesc::Wheel& w : desc.wheels )
	{
		RnVehicleSuspension::Wheel& s = wheels.emplace_back();
		s.joint = w.joint;
		RnVector3 anchor = w.joint->bodies[0] == chassis
			? w.joint->GetOrigin1()
			: w.joint->GetOrigin2();
		s.midpoint = (anchor - chassis->transform.position).Dot( bodies.GetChassisUp() );
		s.forward = (anchor - chassis->worldMassCenter).Dot( bodies.GetChassisForward() );
		RnLimit limit = w.joint->GetSuspensionLimit();
		s.maxTravel = w.joint->IsSuspensionLimitEnabled() ? limit.upper - limit.lower : 2000;
	}

	ConfigureRestLoads( desc, bodies );

	float preload = desc.preloadFraction * bodies.GetChassisWeight();

	for ( RnVehicleSuspension::Wheel& w : wheels )
		w.joint->SetSuspensionRestLoad( w.restLoad - preload );
}
