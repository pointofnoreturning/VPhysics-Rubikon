//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#include "rubikon/vehicle.h"
#include "constraintsizes.h"
#include "rubikon/wheelcontact.h"
#include "rubikon/rnmath.inl"
#include "rubikon/body.h"
#include "rubikon/wheeljoint.h"
#include <cmath>
#include <new>

struct VehicleConstraintHeader
{
	RnVehicleStabilizerConstraint* Stabilizer()
	{
		return reinterpret_cast<RnVehicleStabilizerConstraint*>( this + 1 );
	}

	RnSteeringAngularConstraint1* Steering()
	{
		unsigned char* data = reinterpret_cast<unsigned char*>(this + 1);
		return reinterpret_cast<RnSteeringAngularConstraint1*>( data + (stabilized
			? sizeof(RnVehicleStabilizerConstraint)
			: 0) );
	}

	int Size() const
	{
		return sizeof(*this) + (stabilized ? sizeof(RnVehicleStabilizerConstraint) : 0)
			+ count * sizeof(RnSteeringAngularConstraint1);
	}

	int chassis, count;
	bool stabilized;
	unsigned char padding[7];
};
constexpr int maxSteeringConstraints = 16;
constexpr int maxVehicleConstraintSize = sizeof(VehicleConstraintHeader) + sizeof(RnVehicleStabilizerConstraint)
	+ maxSteeringConstraints * sizeof(RnSteeringAngularConstraint1);

int gVehicleJointConstraintSize = maxVehicleConstraintSize;

int RnVehicle::LoadVelocityConstraints( unsigned char* buffer, RnVector3* velocities, int chassisIndex, int firstWheelIndex, float dt )
{
	VehicleConstraintHeader* h = new (buffer) VehicleConstraintHeader{ chassisIndex, 0, hasStabilizer, {} };

	if ( GetChassisBody()->type == RnBodyType::Static )
		steering.ClearSteeringConstraintLambdas();
	else
		h->count = steering.GetSteeringConstraintCount();

	if ( h->stabilized )
		stabilizer.LoadVelocityConstraints( bodies, h->Stabilizer(), chassisIndex, velocities, dt );

	if ( h->count )
	{
		int indices[32]{ firstWheelIndex };

		for ( int i = 1; i < GetWheelCount(); ++i )
			indices[i] = GetWheelBody(i)->islandIndex;

		steering.LoadVelocityConstraints( bodies, h->Steering(), h->count, chassisIndex, indices, velocities );
	}

	return h->Size();
}

int RnVehicle::SolveVelocityConstraints( unsigned char* buffer, RnVector3* velocities )
{
	VehicleConstraintHeader* h = reinterpret_cast<VehicleConstraintHeader*>(buffer);

	if ( h->stabilized )
		stabilizer.SolveVelocityConstraints( h->Stabilizer(), velocities );

	steering.SolveVelocityConstraints( h->Steering(), h->count, velocities );
	return h->Size();
}

int RnVehicle::SaveVelocityConstraints( unsigned char* buffer )
{
	VehicleConstraintHeader* h = reinterpret_cast<VehicleConstraintHeader*>(buffer);

	if ( h->stabilized )
		stabilizer.SaveVelocityConstraints( h->Stabilizer() );

	steering.SaveVelocityConstraints( h->Steering(), h->count );
	return h->Size();
}

bool RnVehicle::ProjectPositionConstraints()
{
	steering.ProjectPositionConstraints( bodies );
	return true;
}

float RnVehicle::GetConstraintTorque( float dt ) const
{
	if ( !hasStabilizer )
		return 0;

	float roll = stabilizer.GetRollLambda(), pitch = stabilizer.GetPitchLambda();
	return std::sqrt( roll*roll + pitch*pitch ) / dt;
}

float RnVehicle::GetConstraintForce( float dt ) const
{
	return hasStabilizer ? std::abs( stabilizer.GetLinearLambda() ) / dt : 0;
}

RnVehicle::~RnVehicle()
{
	for ( RnVehicleBodies::Wheel& w : bodies.wheels )
		w.joint->SetVehicle( nullptr, -1 );
}

bool RnVehicleDesc::IsValid() const
{
	if ( !chassis || wheels.empty() || wheels.size() > 32 ||
		!( maxSteeringAngle >= 0 && maxSteeringAngle < RnGeometryMath::HalfPi ) )
		return false;

	for ( const RnVehicleDesc::Wheel& w : wheels )
	{
		if ( !w.body || w.body == chassis || !w.joint )
			return false;

		RnBody** pair = w.joint->bodies;

		if ( !( ( pair[0] == chassis && pair[1] == w.body ) ||
		        ( pair[1] == chassis && pair[0] == w.body ) ) )
			return false;
	}

	bool used[32]{};
	int constraints = 0;

	for ( const RnVehicleDesc::Axle& axle : axles )
	{
		if ( axle.indices.empty() )
			return false;

		for ( int i : axle.indices )
		{
			if ( i < 0 || i >= int(wheels.size()) || used[i] )
				return false;

			used[i] = true;
		}

		if ( axle.steered )
			constraints += int(axle.indices.size()) - 1;
	}

	return constraints <= maxSteeringConstraints;
}

RnVehicle* rnFindVehicle( const RnBody* body, int* index )
{
	if ( index )
		*index = -1;

	if ( !body->isVehicleWheel )
		return nullptr;

	for ( RnJointEdge* e = body->joints; e; e = e->next )
	{
		if ( e->joint->type != RnJointType::Wheel || e->joint->bodies[1] != body )
			continue;

		RnWheelJoint* joint = static_cast<RnWheelJoint*>( e->joint );

		if ( joint->GetVehicle() )
		{
			if ( index )
				*index = joint->GetVehicleWheelIndex();

			return joint->GetVehicle();
		}
	}

	return nullptr;
}

RnVehicle::RnVehicle( RnWorld* owner, RnVehicleDesc const& desc )
	: RnJoint( owner, RnJointType::Vehicle, desc.chassis, {{},{0,0,0,1}},
		desc.wheels.front().body, {{},{0,0,0,1}}, true )
	, bodies( desc )
	, aero( desc, bodies )
	, artificial( desc )
	, drivetrain( desc )
	, steering( desc, bodies )
	, suspension( desc, bodies )
	, tires( desc, bodies )
	, hasStabilizer( desc.stabilizeRoll || desc.stabilizePitch )
{
	for ( int i = 0; i < GetWheelCount(); ++i )
		bodies.GetWheelJoint(i)->SetVehicle( this, i );

	if ( hasStabilizer && !desc.stabilizePitch )
		stabilizer.SetPitchFrequency( 0 );

	if ( hasStabilizer && !desc.stabilizeRoll )
		stabilizer.SetRollFrequency( 0 );

	bodies.RefreshWheelContacts();
}

RnVehicleBodies& RnVehicle::GetBodies()
{
	return bodies;
}

const RnVehicleBodies& RnVehicle::GetBodies() const
{
	return bodies;
}

RnVehicleTires& RnVehicle::GetTires()
{
	return tires;
}

const RnVehicleTires& RnVehicle::GetTires() const
{
	return tires;
}

RnBody* RnVehicle::GetChassisBody() const
{
	return bodies.GetChassisBody();
}

float RnVehicle::GetChassisWeight() const
{
	return bodies.GetChassisWeight();
}

RnVector3 RnVehicle::GetLocalChassisForward() const
{
	return bodies.GetLocalChassisForward();
}

RnVector3 RnVehicle::GetChassisForward() const
{
	return bodies.GetChassisForward();
}

RnVector3 RnVehicle::GetChassisLeft() const
{
	return bodies.GetChassisLeft();
}

RnVector3 RnVehicle::GetChassisUp() const
{
	return bodies.GetChassisUp();
}

float RnVehicle::GetChassisPitch() const
{
	return bodies.GetChassisPitch();
}

float RnVehicle::GetChassisYaw() const
{
	return bodies.GetChassisYaw();
}

float RnVehicle::GetChassisRoll() const
{
	return bodies.GetChassisRoll();
}

float RnVehicle::GetForwardSpeed() const
{
	return bodies.GetForwardSpeed();
}

float RnVehicle::GetForwardSpeedRelativeToGround() const
{
	RnVector3 ground{};

	for ( int i = 0; i < GetWheelCount(); ++i )
	{
		RnVector3 point, normal, velocity;
		tires.GetWheelAverageContactProperties( i, bodies, point, normal, velocity );
		ground += velocity;
	}

	if ( GetWheelCount() )
		ground *= (1.0f / GetWheelCount());

	return (bodies.GetVelocity() - ground).Dot( GetChassisForward() );
}

float RnVehicle::GetVerticalSpeed() const
{
	return bodies.GetVerticalSpeed();
}

RnVector3 RnVehicle::GetAngularVelocity() const
{
	return bodies.GetAngularVelocity();
}

float RnVehicle::GetDrivetrainLimitedTopSpeed() const
{
	return drivetrain.GetDrivetrainLimitedTopSpeed();
}

float RnVehicle::GetDrivetrainLimitedTopSpeedReverse() const
{
	return drivetrain.GetDrivetrainLimitedTopSpeedReverse();
}

int RnVehicle::GetAxleCount() const
{
	return drivetrain.GetAxleCount();
}

void RnVehicle::SetAxleMaxHandbrakeTorque( int axle, float torque )
{
	drivetrain.SetAxleMaxHandbrakeTorque( axle, torque );
}

int RnVehicle::GetWheelCount() const
{
	return bodies.GetWheelCount();
}

RnBody* RnVehicle::GetWheelBody( int i ) const
{
	return bodies.GetWheelBody( i );
}

float RnVehicle::GetWheelSpinAngle( int i ) const
{
	return bodies.GetWheelSpinAngle( i );
}

float RnVehicle::GetWheelSpinAngularVelocity( int i ) const
{
	return bodies.GetWheelSpinAngularVelocity( i );
}

bool RnVehicle::IsWheelSteered( int i ) const
{
	return steering.IsWheelSteered( i );
}

float RnVehicle::GetWheelSteeringAngle( int i ) const
{
	return steering.GetWheelAngle( i, bodies );
}

RnVector3 RnVehicle::GetWheelCenter( int i ) const
{
	return bodies.GetWheelCenter( i );
}

RnQuaternion RnVehicle::GetWheelPlaneOrientation( int i ) const
{
	return bodies.GetWheelPlaneOrientation( i );
}

RnVector3 RnVehicle::GetWheelForward( int i ) const
{
	return bodies.GetWheelForward( i );
}

RnVector3 RnVehicle::GetWheelLeft( int i ) const
{
	return bodies.GetWheelLeft( i );
}

RnVector3 RnVehicle::GetWheelUp( int i ) const
{
	return bodies.GetWheelUp( i );
}

float RnVehicle::GetWheelSuspensionTravelFromMidpoint( int i ) const
{
	return suspension.GetWheelTravelFromMidpoint( i, bodies );
}

float RnVehicle::GetWheelMaxTravel( int i ) const
{
	return suspension.GetWheelMaxTravel( i );
}

RnVector3 RnVehicle::GetWheelPosAtMinTravel( int i ) const
{
	float travel = GetWheelSuspensionTravelFromMidpoint(i) + 0.5f*GetWheelMaxTravel(i);
	return bodies.GetWheelCenter(i) + bodies.GetChassisUp() * travel;
}

float RnVehicle::GetWheelCastDistAsFractionOfRadius() const
{
	return suspension.GetWheelCastDistAsFractionOfRadius();
}

void RnVehicle::SetWheelSpringPreloadForce( int i, float preload )
{
	suspension.SetWheelSpringPreloadForce( i, preload );
}

float RnVehicle::GetWheelRadius( int i ) const
{
	return bodies.GetWheelRadius( i );
}

float RnVehicle::GetWheelHalfThickness( int i ) const
{
	return bodies.GetWheelHalfThickness( i );
}

const RnVector3* RnVehicle::GetWheelGJKHullVertices( int i ) const
{
	return bodies.GetWheelGJKHullVertices( i );
}

int RnVehicle::GetWheelGJKHullVertexCount( int i ) const
{
	return bodies.GetWheelGJKHullVertexCount( i );
}

bool RnVehicle::IsWheelInContact( int i ) const
{
	return tires.IsWheelInContact( i );
}

float RnVehicle::GetWheelRollingFrictionBlend( int i ) const
{
	return tires.GetWheelRollingFrictionBlend( i );
}

float RnVehicle::GetWheelLateralSlip( int i ) const
{
	return tires.GetWheelLateralSlip( i );
}

float RnVehicle::GetWheelLongitudinalSlip( int i ) const
{
	return tires.GetWheelLongitudinalSlip( i );
}

float RnVehicle::GetWheelNormalizedCombinedSlip( int i ) const
{
	return tires.GetWheelNormalizedCombinedSlip( i );
}

float RnVehicle::GetWheelLateralPeakSlip( int i ) const
{
	return tires.GetWheelLateralPeakSlip( i );
}

float RnVehicle::GetWheelLateralFullSlidingSlip( int i ) const
{
	return tires.GetWheelLateralFullSlidingSlip( i );
}

float RnVehicle::GetWheelLongitudinalPeakSlip( int i ) const
{
	return tires.GetWheelLongitudinalPeakSlip( i );
}

float RnVehicle::GetWheelLongitudinalFullSlidingSlip( int i ) const
{
	return tires.GetWheelLongitudinalFullSlidingSlip( i );
}

float RnVehicle::GetWheelLateralEffectiveFrictionCoeff( int i ) const
{
	return tires.GetWheelLateralEffectiveFrictionCoeff( i );
}

float RnVehicle::GetWheelLongitudinalEffectiveFrictionCoeff( int i ) const
{
	return tires.GetWheelLongitudinalEffectiveFrictionCoeff( i );
}

float RnVehicle::GetWheelCurMaxLateralFrictionForce( int i ) const
{
	return tires.GetWheelCurMaxLateralFrictionForce( i );
}

float RnVehicle::GetWheelCurMaxLongitudinalFrictionForce( int i ) const
{
	return tires.GetWheelCurMaxLongitudinalFrictionForce( i );
}

float RnVehicle::GetWheelOtherSurfaceFrictionCoeff( int i ) const
{
	return tires.GetWheelOtherSurfaceFrictionCoeff( i );
}

void RnVehicle::GetWheelLateralFrictionCurve( int i, int count, float* samples ) const
{
	tires.GetWheelLateralFrictionCurve( i, count, samples );
}

void RnVehicle::GetWheelLongitudinalFrictionCurve( int i, int count, float* samples ) const
{
	tires.GetWheelLongitudinalFrictionCurve( i, count, samples );
}

void RnVehicle::GetWheelAverageContactProperties( int i, RnVector3& point, RnVector3& normal ) const
{
	RnVector3 velocity;
	tires.GetWheelAverageContactProperties( i, bodies, point, normal, velocity );
}

float RnVehicle::GetSmallestWheelContactPlanePitch() const
{
	return tires.GetSmallestWheelContactPlanePitch();
}

void RnVehicle::SetWheelFrictionScale( int i, float scale )
{
	tires.SetWheelFrictionScale( i, scale );
}

void RnVehicle::SetWheelContactMaterialOverride( int i, RnVehicleSurfaceMaterial const& material )
{
	tires.SetWheelContactMaterialOverride( i, material );
}

void RnVehicle::ClearWheelContactMaterialOverride( int i )
{
	tires.ClearWheelContactMaterialOverride( i );
}

const RnVehicleSurfaceMaterial* RnVehicle::GetWheelContactMaterialOverride( int i ) const
{
	return tires.GetWheelContactMaterialOverride( i );
}

unsigned int RnVehicle::GetWheelInFluidType( int i ) const
{
	return tires.GetWheelInFluidType( i );
}

float RnVehicle::GetFractionOfWheelSubmerged( int i ) const
{
	return tires.GetFractionOfWheelSubmerged( i );
}

float RnVehicle::GetWheelFluidFrictionScale( int i ) const
{
	return tires.GetWheelFluidFrictionScale( i );
}

float RnVehicle::GetWheelFluidDrag( int i ) const
{
	return tires.GetWheelFluidDrag( i );
}

void RnVehicle::ModifyPendingWheelFluidState( int i, unsigned int type, float fraction, float frictionScale, float drag )
{
	tires.ModifyPendingWheelFluidState( i, type, fraction, frictionScale, drag );
}

RnVector3 RnVehicle::GetLinearDragLever() const
{
	return aero.GetLinearDragLever();
}

RnVector3 RnVehicle::GetFrontDownforceLever() const
{
	return aero.GetFrontDownforceLever();
}

RnVector3 RnVehicle::GetRearDownforceLever() const
{
	return aero.GetRearDownforceLever();
}

RnVector3 RnVehicle::GetLinearDragForce() const
{
	return aero.GetLinearDragForce();
}

RnVector3 RnVehicle::GetAngularDragTorque() const
{
	return aero.GetAngularDragTorque();
}

RnVector3 RnVehicle::GetFrontDownforce() const
{
	return aero.GetFrontDownforce();
}

RnVector3 RnVehicle::GetRearDownforce() const
{
	return aero.GetRearDownforce();
}

float RnVehicle::GetThrottle() const
{
	return drivetrain.GetThrottle();
}

void RnVehicle::SetThrottle( float value )
{
	drivetrain.SetThrottle( value );
}

float RnVehicle::GetBrake() const
{
	return drivetrain.GetBrake();
}

void RnVehicle::SetBrake( float value )
{
	drivetrain.SetBrake( value );
}

float RnVehicle::GetHandbrake() const
{
	return drivetrain.GetHandbrake();
}

void RnVehicle::SetHandbrake( float value )
{
	drivetrain.SetHandbrake( value );
}

float RnVehicle::GetSteeringInput() const
{
	return steering.GetSteeringInput();
}

void RnVehicle::SetSteeringInput( float value )
{
	steering.SetSteeringInput( value );
}

void RnVehicle::SetSteeringAngle( float requestedAngle )
{
	steering.SetSteeringAngle( requestedAngle );
}

float RnVehicle::GetMaxSteeringAngle() const
{
	return steering.GetMaxSteeringAngle();
}

void RnVehicle::SetSteeringMotorEnabled( bool enabled )
{
	steering.SetSteeringMotorEnabled( enabled );
}

void RnVehicle::SetDriveTorqueScale( float value )
{
	drivetrain.SetDriveTorqueScale( value );
}

void RnVehicle::SetDrivetrainLimitedTopSpeed( float value )
{
	drivetrain.SetDrivetrainLimitedTopSpeed( value );
}

void RnVehicle::SetDrivetrainLimitedTopSpeedScale( float value )
{
	drivetrain.SetDrivetrainLimitedTopSpeedScale( value );
}

void RnVehicle::SetTargetStabilizedPitch( float value )
{
	if ( hasStabilizer )
		stabilizer.SetTargetPitch( value );
}

float RnVehicle::GetTargetStabilizedPitch() const
{
	return hasStabilizer ? stabilizer.GetTargetPitch() : 0;
}

void RnVehicle::SetStabilizedPitchFrequency( float value )
{
	if ( hasStabilizer )
		stabilizer.SetPitchFrequency( value );
}

float RnVehicle::GetStabilizedPitchFrequency() const
{
	return hasStabilizer ? stabilizer.GetPitchFrequency() : 0;
}

void RnVehicle::SetTargetStabilizedRoll( float value )
{
	if ( hasStabilizer )
		stabilizer.SetTargetRoll( value );
}

float RnVehicle::GetTargetStabilizedRoll() const
{
	return hasStabilizer ? stabilizer.GetTargetRoll() : 0;
}

void RnVehicle::SetStabilizedRollFrequency( float value )
{
	if ( hasStabilizer )
		stabilizer.SetRollFrequency( value );
}

float RnVehicle::GetStabilizedRollFrequency() const
{
	return hasStabilizer ? stabilizer.GetRollFrequency() : 0;
}

void RnVehicle::SetStabilizerFadeOutStartAngle( float value )
{
	if ( hasStabilizer )
		stabilizer.SetFadeOutStartAngle( value );
}

void RnVehicle::SetStabilizerFadeOutEndAngle( float value )
{
	if ( hasStabilizer )
		stabilizer.SetFadeOutEndAngle( value );
}

RnVehicleStabilizer* RnVehicle::GetStabilizer()
{
	return hasStabilizer ? &stabilizer : nullptr;
}

const RnVehicleStabilizer* RnVehicle::GetStabilizer() const
{
	return hasStabilizer ? &stabilizer : nullptr;
}

float RnVehicle::GetHighCenteredThrustImpulse() const
{
	return artificial.GetHighCenteredThrustImpulse();
}

float RnVehicle::GetStraighteningYawDamping() const
{
	return artificial.GetStraighteningYawDamping();
}

void RnVehicle::SetArtificialDrag( float value )
{
	artificial.SetArtificialDrag( value );
}

RnVehicleBodies::CastResult RnVehicle::CastWheel( int i, RnVector3 const& startPosition, RnVector3 const& displacement ) const
{
	return bodies.CastWheel( i, startPosition, displacement );
}

void RnVehicle::OnPreSolve( float dt )
{
	aero.OnPreSolve( dt, bodies );
	artificial.OnPreSolve( dt, bodies, drivetrain, steering );
	drivetrain.OnPreSolve( bodies, tires );

	if ( hasStabilizer )
		stabilizer.OnPreSolve( bodies, tires );

	tires.OnPreSolve( bodies );
}

void RnVehicle::ProcessWheelContacts()
{
	for ( const RnVehicleBodies::Wheel& w : bodies.wheels )
		if ( w.body && w.body->activeIndex >= 0 )
			RnWheelContact::CullSeamManifolds( *w.body );
}

void RnVehicle::OnPostSolve( float dt )
{
	tires.OnPostSolve( dt );
}
