//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#include "vrn_constraint.h"
#include "vrn_util.h"

#include "vrn_constraint_group.h"
#include "rubikon/body.h"
#include "rubikon/distancejoint.h"
#include "rubikon/prismaticjoint.h"
#include "rubikon/pulley.h"
#include "rubikon/revolutejoint.h"
#include "rubikon/rigidjoint.h"
#include "rubikon/rnmath.inl"
#include "vrn_environment.h"
#include "rubikon/sphericaljoint.h"
#include "tier1/convar.h"

static ConVar vrn_constraint_strength_scale("vrn_constraint_strength_scale","2.5",FCVAR_CHEAT);

static ConVar blockSolver("vrn_constraint_use_block_solver","1",FCVAR_REPLICATED);
static ConVar ragdollBlock("vrn_constraint_use_block_solver_ragdoll","0",FCVAR_REPLICATED);
static ConVar motorScale("vrn_constraint_motor_fudge","5",FCVAR_REPLICATED,
	"Fudge factor of speed + force for sliding constraint motors");
static ConVar ragdollFriction("vrn_constraint_ragdoll_friction_fudge","3",FCVAR_REPLICATED,
	"Fudge factor of joint friction for ragdoll constraints");
static ConVar hingeFriction("vrn_constraint_ragdoll_hinge_friction_fudge","1",FCVAR_REPLICATED,
	"Fudge factor of joint friction for ragdoll constraints with a single degree of freedom...");
static ConVar ragdollCCD("vrn_ragdoll_ccd","0",FCVAR_REPLICATED,
	"Whether or not to enable CCD for ragdolls... TOI + ragdolls can be a bit funky as it doesn't consider joints and restitutions of those systems...");

static float FrictionScale( const constraint_ragdollparams_t& p )
{
	int count = 0;

	for ( const constraint_axislimit_t& axis : p.axes )
		count += axis.minRotation != axis.maxRotation;

	return count == 1 ? hingeFriction.GetFloat() : ragdollFriction.GetFloat();
}

static float MotorTorque( float torque )
{
	return std::abs(torque)*SourceToVrn::RadiansPerDegree*MetresToInches*MetresToInches;
}

static void AngularMotor( RnRevoluteJoint* hinge, float speed, float torque )
{
	if ( torque == 0 )
		return hinge->DisableMotor();

	hinge->EnableMotor();
	hinge->SetAngularMotor({speed*SourceToVrn::RadiansPerDegree,torque});
}

void CPhysicsConstraint::Activate()
{
	if ( joint )
		world->EnableJoint(joint);
}

void CPhysicsConstraint::Deactivate()
{
	if ( joint )
		world->DisableJoint(joint);
}

void CPhysicsConstraint::SetGameData( void* gameData )
{
	data = gameData;
}

void* CPhysicsConstraint::GetGameData() const
{
	return data;
}

IPhysicsObject* CPhysicsConstraint::GetReferenceObject() const
{
	return reference.object;
}

IPhysicsObject* CPhysicsConstraint::GetAttachedObject() const
{
	return attached.object;
}

void CPhysicsConstraint::SetLinearMotor( float speed, float maxLinearImpulse )
{
	if ( !joint || type != ConstraintSliding )
		return;

	params.sliding.SetLinearMotor(speed,maxLinearImpulse);
	RnPrismaticJoint* slider = static_cast<RnPrismaticJoint*>(joint);
	float scale = motorScale.GetFloat();
	float force = std::abs(maxLinearImpulse)*scale;
	if ( force == 0 )
		return slider->DisableMotor();

	slider->EnableMotor();
	slider->SetLinearMotor({speed*scale,force});
}

void CPhysicsConstraint::SetAngularMotor( float rotSpeed, float maxAngularImpulse )
{
	if ( !joint )
		return;

	float torque = MotorTorque(maxAngularImpulse);
	if ( type == ConstraintHinge )
	{
		params.hinge.hingeAxis.angularVelocity = rotSpeed;
		params.hinge.hingeAxis.torque = std::abs(maxAngularImpulse);
		AngularMotor(static_cast<RnRevoluteJoint*>(joint),rotSpeed,torque);
	}
	else if ( type == ConstraintRagdoll && rotSpeed == 0 )
	{
		torque *= FrictionScale(params.ragdoll);
		if ( joint->type == RnJointType::Revolute )
		{
			AngularMotor(static_cast<RnRevoluteJoint*>(joint),0,torque);
		}
		else if ( joint->type == RnJointType::Spherical )
		{
			RnSphericalJoint* sphere = static_cast<RnSphericalJoint*>(joint);
			if ( torque == 0 )
				return sphere->DisableMotor();

			sphere->EnableMotor();
			sphere->SetAngularMotor({sphere->GetAngularMotor().speed,torque});
		}
	}
}

void CPhysicsConstraint::UpdateRagdollTransforms( const matrix3x4_t& constraintToReference, const matrix3x4_t& constraintToAttached )
{
}

bool CPhysicsConstraint::GetConstraintTransform( matrix3x4_t* pConstraintToReference, matrix3x4_t* pConstraintToAttached ) const
{
	if ( pConstraintToReference && reference.object )
		reference.object->GetPositionMatrix(pConstraintToReference);

	if ( pConstraintToAttached && attached.object )
		attached.object->GetPositionMatrix(pConstraintToAttached);

	return true;
}

bool CPhysicsConstraint::GetConstraintParams( constraint_breakableparams_t* pParams ) const
{
	if ( !pParams || type == ConstraintNone )
		return false;

	switch ( type )
	{
		case ConstraintRagdoll: *pParams = params.ragdoll.constraint; break;
		case ConstraintHinge: *pParams = params.hinge.constraint; break;
		case ConstraintFixed: *pParams = params.fixed.constraint; break;
		case ConstraintBallsocket: *pParams = params.ball.constraint; break;
		case ConstraintSliding: *pParams = params.sliding.constraint; break;
		case ConstraintPulley: *pParams = params.pulley.constraint; break;
		case ConstraintLength: *pParams = params.length.constraint; break;
		default: pParams->Defaults();
	}

	return true;
}

void CPhysicsConstraint::OutputDebugInfo()
{
}

CPhysicsConstraint::CPhysicsConstraint( CPhysicsEnvironment* env, IPhysicsObject* first, IPhysicsObject* second, constraintType_t kind, RnJoint* existing, void* gameData )
	: joint(existing)
	, type(kind)
	, data(gameData)
	, environment(env)
	, world(&env->world)
{
	reference.attachment = attached.attachment = this;
	reference.SetObject(static_cast<CPhysicsObject*>(first));
	attached.SetObject(static_cast<CPhysicsObject*>(second));
	if ( joint )
		joint->userData = this;
}

void CPhysicsConstraint::UpdateRagdollContinuous( RnBody* body )
{
	if ( !body )
		return;

	body->allowTOI = true;

	for ( RnJointEdge* edge = body->joints; edge; edge = edge->next )
	{
		CPhysicsConstraint* constraint = static_cast<CPhysicsConstraint*>(edge->joint->userData);
		if ( constraint && constraint->type == ConstraintRagdoll )
		{
			body->allowTOI = ragdollCCD.GetBool();
			break;
		}
	}
}

void CPhysicsConstraint::OnVRnObjectDetached( CPhysicsObject* object, bool destroyed )
{
	if ( !destroyed || !joint )
		return;

	DestroyConstraint();
	environment->NotifyConstraintDisabled(this);
}

void CPhysicsConstraint::OnGroupDeleted( IPhysicsConstraintGroup* deletedGroup )
{
	group = nullptr;
}

void CPhysicsConstraint::DestroyConstraint()
{
	if ( !joint )
		return;

	RnBody* a = joint->bodies[0];
	RnBody* b = joint->bodies[1];
	world->RemoveJoint(joint);
	joint = nullptr;
	if ( type == ConstraintRagdoll )
	{
		UpdateRagdollContinuous(a);
		UpdateRagdollContinuous(b);
	}
}

void CPhysicsConstraint::WriteToTemplate( vphysics_save_cphysicsconstraint_t& header, vphysics_save_constraint_t& saved ) const
{
	header.constraintType = type;
	if ( !joint )
		return;

	header.pGroup = group;
	header.pObjReference = reference.object;
	header.pObjAttached = attached.object;
	saved = params;
	bool active = joint->enabled;
	switch ( type )
	{
		case ConstraintRagdoll: saved.ragdoll.isActive = saved.ragdoll.constraint.isActive = active; break;
		case ConstraintHinge:
		{
			RnTransform frame = joint->GetFrame1();
			saved.hinge.worldPosition = VrnToSource::Unitless(frame.position);
			saved.hinge.worldAxisDirection = VrnToSource::Unitless(frame.orientation.Rotate( {0,0,1} ));
			saved.hinge.constraint.isActive = active;
			break;
		}
		case ConstraintFixed: saved.fixed.constraint.isActive = active; break;
		case ConstraintBallsocket: saved.ball.constraint.isActive = active; break;
		case ConstraintSliding: saved.sliding.constraint.isActive = active; break;
		case ConstraintPulley: saved.pulley.constraint.isActive = active; break;
		case ConstraintLength: saved.length.constraint.isActive = active; break;
		default: break;
	}
}

CPhysicsConstraint::~CPhysicsConstraint()
{
	SetGroup(nullptr);
	DestroyConstraint();
}

void CPhysicsConstraint::SetGroup( IPhysicsConstraintGroup* newGroup )
{
	if ( group )
		static_cast<CPhysicsConstraintGroup*>(group)->RemoveConstraint(this);

	group = newGroup;
	if ( group )
		static_cast<CPhysicsConstraintGroup*>(group)->AddConstraint(this);
}

void CPhysicsConstraint::InitialiseRagdoll( IPhysicsConstraintGroup* newGroup, constraint_ragdollparams_t const& settings )
{
	SetGroup(newGroup);
	type = ConstraintRagdoll;
	params.ragdoll = settings;
	RnBody* a = reference.object->body;
	RnBody* b = attached.object->body;
	RnTransform frameA = SourceToVrn::Transform(settings.constraintToReference);
	RnTransform frameB = SourceToVrn::Transform(settings.constraintToAttached);
	RnLimit limits[3];
	int count = 0, index = 0;

	for ( int i = 0; i < 3; ++i )
	{
		const constraint_axislimit_t& axis = settings.axes[i];
		float lo = axis.minRotation*SourceToVrn::RadiansPerDegree;
		float hi = axis.maxRotation*SourceToVrn::RadiansPerDegree;
		limits[i] = settings.useClockwiseRotations ? RnLimit{-hi,-lo} : RnLimit{lo,hi};
		if ( limits[i].upper-limits[i].lower > (5 * SourceToVrn::RadiansPerDegree) )
		{
			++count;
			index = i;
		}
	}

	float mass = a->inverseMass > 0 ? 1/a->inverseMass : 0;
	bool block = ragdollBlock.GetBool();
	if ( count == 0 )
	{
		joint = world->AddRigidJoint(a,frameA,b,frameB,true,block);
	}
	else if ( count == 1 )
	{
		// Rotate joint Z onto the single free axis.
		constexpr float h = std::numbers::sqrt2_v<float> / 2;
		constexpr RnQuaternion rotations[] = {{0,h,0,h},{-h,0,0,h},{0,0,0,1}};
		frameA.orientation *= rotations[index];
		frameB.orientation *= rotations[index];
		RnRevoluteJoint* hinge = world->AddRevoluteJoint(a,frameA,b,frameB,true,block);
		hinge->EnableLimit();
		hinge->SetLimit(limits[index]);
		const constraint_axislimit_t& axis = settings.axes[index];
		float torque = std::abs(axis.torque*SquareMetresToSquareInches)*mass*FrictionScale(settings);
		if ( torque )
			AngularMotor(hinge,axis.angularVelocity,torque);

		joint = hinge;
	}
	else
	{
		// Local XYZ becomes YZX. X supplies twist, the wider of Y/Z supplies swing.
		constexpr RnQuaternion cycle{.5f,.5f,.5f,.5f};
		frameA.orientation *= cycle;
		frameB.orientation *= cycle;
		bool useY = limits[1].upper-limits[1].lower > limits[2].upper-limits[2].lower;
		RnLimit swing = limits[useY ? 1 : 2];
		float halfAngle = (swing.lower+swing.upper)*.25f;
		float s = std::sin(halfAngle);
		frameA.orientation *= RnQuaternion{useY?s:0,useY?0:s,0,std::cos(halfAngle)};

		RnSphericalJoint* sphere = world->AddSphericalJoint(a,frameA,b,frameB,true);
		sphere->EnableTwistLimit();
		sphere->SetTwistLimit({std::min(limits[0].lower,-SourceToVrn::RadiansPerDegree),std::max(limits[0].upper,SourceToVrn::RadiansPerDegree)});

		sphere->EnableSwingLimit();
		sphere->SetSwingLimit(std::max((swing.upper-swing.lower)*.5f,SourceToVrn::RadiansPerDegree));
		const constraint_axislimit_t (&axes)[3] = settings.axes;
		float average = (axes[0].torque+axes[1].torque+axes[2].torque)/3;
		float torque = std::abs(average)*SquareMetresToSquareInches*mass*FrictionScale(settings);
		if ( torque )
		{
			sphere->EnableMotor();
			sphere->SetAngularMotor({RnVector3{axes[1].angularVelocity,axes[2].angularVelocity,axes[0].angularVelocity} * SourceToVrn::RadiansPerDegree,torque});
		}

		joint = sphere;
	}

	if ( settings.onlyAngularLimits )
		joint->DisableLinearConstraints();

	joint->userData = this;
	UpdateRagdollContinuous(a);
	UpdateRagdollContinuous(b);
	if ( group || !settings.isActive )
		Deactivate();
}

void CPhysicsConstraint::InitialiseHinge( IPhysicsConstraintGroup* newGroup, constraint_hingeparams_t const& settings )
{
	SetGroup(newGroup);
	type = ConstraintHinge;
	params.hinge = settings;
	RnBody* a = reference.object->body;
	RnBody* b = attached.object->body;
	RnRevoluteJoint* hinge = world->AddRevoluteJoint(a,b,SourceToVrn::Unitless(settings.worldPosition),SourceToVrn::Unitless(settings.worldAxisDirection),true,blockSolver.GetBool());

	const constraint_axislimit_t& axis = settings.hingeAxis;
	if ( axis.minRotation != axis.maxRotation )
	{
		hinge->SetLimit({axis.minRotation*SourceToVrn::RadiansPerDegree,axis.maxRotation*SourceToVrn::RadiansPerDegree});

		hinge->EnableLimit();
	}

	if ( axis.torque )
		AngularMotor(hinge,axis.angularVelocity,MotorTorque(axis.torque));

	joint = hinge;
	joint->userData = this;
	if ( group || !settings.constraint.isActive )
		Deactivate();
}

void CPhysicsConstraint::InitialiseSliding( IPhysicsConstraintGroup* newGroup, constraint_slidingparams_t const& settings )
{
	SetGroup(newGroup);
	type = ConstraintSliding;
	params.sliding = settings;
	RnBody* a = reference.object->body;
	RnBody* b = attached.object->body;
	RnTransform relative = SourceToVrn::Transform(settings.attachedRefXform);
	RnVector3 z = SourceToVrn::Unitless( settings.slideAxisRef ).UnitOr( {} );
	RnVector3 perpendicular = std::abs( z.x ) < RnGeometryMath::TangentAxisThreshold
		? RnVector3{ 0, z.z, -z.y }
		: RnVector3{ z.y, -z.x, 0 };

	RnVector3 y = perpendicular.UnitOr( {} );
	RnVector3 x = y.Cross( z );

	RnQuaternion rotation = rnQuaternionFromBasis( x, y, z );

	RnPrismaticJoint* slider = world->AddPrismaticJoint(a,{relative.position,rotation},
		b,{{},relative.orientation.Conjugate() * rotation},true,blockSolver.GetBool());

	if ( settings.limitMin != settings.limitMax )
	{
		slider->EnableLimit();
		slider->SetLimit({settings.limitMin,settings.limitMax});
	}

	joint = slider;
	if ( settings.friction )
		SetLinearMotor(settings.velocity,settings.friction);

	joint->userData = this;
	if ( group || !settings.constraint.isActive )
		Deactivate();
}

void CPhysicsConstraint::InitialiseBallsocket( IPhysicsConstraintGroup* newGroup, constraint_ballsocketparams_t const& settings )
{
	SetGroup(newGroup);
	type = ConstraintBallsocket;
	params.ball = settings;
	auto frame = []( const Vector& p ) -> RnTransform
	{
		return {SourceToVrn::Unitless(p),{0,0,0,1}};
	};

	joint = world->AddSphericalJoint(reference.object->body,frame(settings.constraintPosition[0]),
		attached.object->body,frame(settings.constraintPosition[1]),true);

	joint->userData = this;
	if ( group || !settings.constraint.isActive )
		Deactivate();
}

void CPhysicsConstraint::InitialisePulley( IPhysicsConstraintGroup* newGroup, constraint_pulleyparams_t const& settings )
{
	SetGroup(newGroup);
	type = ConstraintPulley;
	params.pulley = settings;
	RnBody* a = reference.object->body;
	RnBody* b = attached.object->body;
	RnPulleyJoint* pulley = world->AddPulleyJoint(a,a->transform.TransformPoint( SourceToVrn::Unitless(settings.objectPosition[0]) ),SourceToVrn::Unitless(settings.pulleyPosition[0]),
		b,b->transform.TransformPoint( SourceToVrn::Unitless(settings.objectPosition[1]) ),SourceToVrn::Unitless(settings.pulleyPosition[1]),settings.gearRatio,settings.isRigid,true);

	if ( settings.totalLength > 0 )
	{
		float length = pulley->GetRestLength1()+settings.gearRatio*pulley->GetRestLength2();
		if ( length <= 1.f/32 )
		{
			pulley->SetRestLength1(settings.totalLength);
			pulley->SetRestLength2(0);
		}
		else
		{
			float scale = settings.totalLength/length;
			pulley->SetRestLength1(pulley->GetRestLength1()*scale);
			pulley->SetRestLength2(pulley->GetRestLength2()*scale);
		}
	}

	joint = pulley;
	joint->userData = this;
	if ( group || !settings.constraint.isActive )
		Deactivate();
}

void CPhysicsConstraint::InitialiseFixed( IPhysicsConstraintGroup* newGroup, constraint_fixedparams_t const& settings )
{
	SetGroup(newGroup);
	type = ConstraintFixed;
	params.fixed = settings;
	RnBody* a = reference.object->body;
	RnBody* b = attached.object->body;
	joint = world->AddRigidJoint(a,SourceToVrn::Transform(settings.attachedRefXform),b,{{},{0,0,0,1}},true,blockSolver.GetBool());

	joint->userData = this;
	if ( group || !settings.constraint.isActive )
		Deactivate();
}

void CPhysicsConstraint::InitialiseLength( IPhysicsConstraintGroup* newGroup, constraint_lengthparams_t const& settings )
{
	SetGroup(newGroup);
	type = ConstraintLength;
	params.length = settings;
	RnBody* a = reference.object->body;
	RnBody* b = attached.object->body;
	RnDistanceJoint* rope = world->AddDistanceJoint(a,{SourceToVrn::Unitless(settings.objectPosition[0]),{0,0,0,1}},
		b,{SourceToVrn::Unitless(settings.objectPosition[1]),{0,0,0,1}},true);

	rope->SetLength(settings.totalLength);
	if ( settings.totalLength != settings.minLength )
	{
		rope->EnableSpring();
		rope->EnableSpringLimit();
		rope->SetSpringLimit({settings.minLength,settings.totalLength});
	}

	joint = rope;
	joint->userData = this;
	if ( group || !settings.constraint.isActive )
		Deactivate();
}

bool ExceedsLinearLimit( const CPhysicsObject* object, float scale, float impulse, float limit )
{
	if ( !object || !object->IsMoveable() )
		return false;

	float mass = object->GetMass();
	if ( scale > 0 )
		mass *= scale;

	mass = std::min(mass,50000.f);
	return mass > 0 && impulse*impulse/mass >= limit*limit;
}

bool CPhysicsConstraint::PostSimulation( float )
{
	if ( !joint || !joint->enabled )
		return false;

	constraint_breakableparams_t limits;
	if ( !GetConstraintParams(&limits) )
		return false;

	float factor = 1.f/vrn_constraint_strength_scale.GetFloat();
	if ( limits.forceLimit > 0 && limits.forceLimit < 1e12f )
	{
		float impulse = joint->GetConstraintForce(1)*factor;

		if ( ExceedsLinearLimit(reference.object,limits.bodyMassScale[0],impulse,limits.forceLimit)
			|| ExceedsLinearLimit(attached.object,limits.bodyMassScale[1],impulse,limits.forceLimit) )
		{
			return true;
		}
	}

	return limits.torqueLimit > 0 && limits.torqueLimit < 1e12f &&
		joint->GetConstraintTorque(1)*factor > SourceToVrn::RadiansPerDegree * limits.torqueLimit *
			MetresToInches * MetresToInches;
}
