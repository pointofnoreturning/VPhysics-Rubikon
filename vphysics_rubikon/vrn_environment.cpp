//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#include "vrn_environment.h"
#include "vrn_physics.h"
#include "vrn_constraint.h"
#include "vrn_spring.h"
#include "vrn_fluid_controller.h"
#include "vrn_saverestore.h"
#include "vrn_constraint_group.h"
#include "vrn_motion_controller.h"
#include "tier1/convar.h"
#include "vrn_debugrender.h"
#include "rubikon/rnmath.inl"
#include "rubikon/joint.h"
#include "vrn_object.h"
#include "vrn_physcollide.h"
#include "vrn_shadow_controller.h"
#include "vrn_player_controller.h"
#include "rubikon/hullshape.h"
#include "rubikon/meshshape.h"
#include "rubikon/sphereshape.h"
#include "vrn_util.h"

#include "const.h"
#include "tier1/strtools.h"
#include <cstring>
#include "vphysics/performance.h"
#include "vphysics/stats.h"

ConVar vrn_disable_restitution_with_joints( "vrn_disable_restitution_with_joints", "0", FCVAR_CHEAT,
	"Whether or not to disable restitution on bodies with dynamic<->dynamic joints." );
ConVar vrn_soft_contact_mass_ratio( "vrn_soft_contact_mass_ratio", "-1", FCVAR_CHEAT,
	"The mass ratio of which if an object pair exceeds, a 'soft' contact will be used instead. "
	"-1 to disable soft contacts. 10 is a good starting value if you want this behaviour." );
static ConVar vrn_ccd("vrn_ccd","1",0,"Whether or not continuous collision detection will be enabled.");
static ConVar vrn_sleep_auto("vrn_sleep_auto","1",0,"Whether or not to enable automatic sleeping of objects.");
static ConVar vrn_iterations_velocity("vrn_iterations_velocity","8",0,"Number of velocity steps to perform.",true,0,true,32);
static ConVar vrn_iterations_position("vrn_iterations_position","3",0,"Number of position steps to perform.",true,0,true,32);
static ConVar vrn_gravity_scale("vrn_gravity_scale","1",FCVAR_CHEAT,"Scale applied to the gravity of physics objects. Does not affect the player.");
static ConVar vrn_singlestep("vrn_singlestep","0",FCVAR_CHEAT,"Enable single-step mode. (Server only!)");

static bool singleStep = false;

void CPhysicsEnvironment::SetDebugOverlay( CreateInterfaceFn debugOverlayFactory )
{
	environmentOverlay = nullptr;
	if ( debugOverlayFactory )
	{
		environmentOverlay = static_cast<IVDebugOverlay*>( debugOverlayFactory( "VDebugOverlay003", nullptr ) );

		s_Physics.SetDebugOverlay( environmentOverlay );
	}
}

IVPhysicsDebugOverlay* CPhysicsEnvironment::GetDebugOverlay()
{
	return nullptr;
}

void CPhysicsEnvironment::SetGravity( const Vector& gravityVector )
{
	alternateGravity = SourceToVrn::Unitless(gravityVector);
	world.gravity = alternateGravity * gravityScale;
}

void CPhysicsEnvironment::GetGravity( Vector* pGravityVector ) const
{
	*pGravityVector = VrnToSource::Unitless(alternateGravity);
}

void CPhysicsEnvironment::SetAirDensity( float density )
{
	dragController->SetAirDensity(density);
}

float CPhysicsEnvironment::GetAirDensity() const
{
	return dragController->GetAirDensity();
}

static RnBody* CreateBody( RnWorld& world, const Vector& p, const QAngle& a, bool fixed )
{
	RnBody* b = world.AddBody();
	b->SetType( fixed ? RnBodyType::Static : RnBodyType::Dynamic, true );
	b->SetPosition( SourceToVrn::Unitless(p), true );
	b->SetOrientation( SourceToVrn::Angle(a), true );
	if ( !fixed )
		b->Sleep();

	return b;
}

IPhysicsObject* CPhysicsEnvironment::CreatePolyObject( const CPhysCollide* pCollisionModel, int materialIndex, const Vector& position, const QAngle& angles, objectparams_t* pParams )
{
	objectparams_t params = *pParams;
	params.mass = std::min(50000.f,std::max(0.1f,params.mass));
	RnBody* body = CreateBody(world,position,angles,false);
	AddCollideShapes(body,pCollisionModel);
	CPhysCollide* model = const_cast<CPhysCollide*>(pCollisionModel);
	return new CPhysicsObject(body,model,this,false,materialIndex,&params);
}

IPhysicsObject* CPhysicsEnvironment::CreatePolyObjectStatic( const CPhysCollide* pCollisionModel, int materialIndex, const Vector& position, const QAngle& angles, objectparams_t* pParams )
{
	objectparams_t params = *pParams;
	params.mass = std::min(50000.f,std::max(0.1f,params.mass));
	RnBody* body = CreateBody(world,position,angles,true);
	AddCollideShapes(body,pCollisionModel);
	CPhysCollide* model = const_cast<CPhysCollide*>(pCollisionModel);
	return new CPhysicsObject(body,model,this,true,materialIndex,&params);
}

IPhysicsObject* CPhysicsEnvironment::CreateSphereObject( float radius, int materialIndex, const Vector& position, const QAngle& angles, objectparams_t* pParams, bool isStatic )
{
	objectparams_t params = *pParams;
	params.mass = std::min(50000.f,std::max(0.1f,params.mass));
	RnBody* body = CreateBody(world,position,angles,isStatic);
	if ( params.volume <= 0 )
		params.volume = radius*radius*radius*(4 * RnGeometryMath::Pi / 3);

	body->AddSphere( {{},radius}, RnDefaultMaterial, RnDefaultFilter, true );
	static CPhysCollide dummy;
	CPhysCollide* model = &dummy;
	return new CPhysicsObject(body,model,this,isStatic,materialIndex,&params);
}

void CPhysicsEnvironment::DestroyObject( IPhysicsObject* pObject )
{
	CPhysicsObject* object = static_cast<CPhysicsObject*>(pObject);
	if ( !object || (object->callbacks & 0x400) )
		return;

	object->callbacks |= 0x400;
	if ( simulating || queueDeletes )
		pendingDeletes.push_back(object);
	else
		RemoveBodyAndDeleteObject(object);
}

IPhysicsFluidController* CPhysicsEnvironment::CreateFluidController( IPhysicsObject* pFluidObject, fluidparams_t* pParams )
{
	CPhysicsFluidController* controller = new CPhysicsFluidController( &world, static_cast<CPhysicsObject*>(pFluidObject), pParams );

	controllers.push_back(controller);
	return controller;
}

void CPhysicsEnvironment::DestroyFluidController( IPhysicsFluidController* pFluid )
{
	CPhysicsFluidController* controller = static_cast<CPhysicsFluidController*>(pFluid);
	Erase( controllers, controller );
	delete controller;
}

IPhysicsSpring* CPhysicsEnvironment::CreateSpring( IPhysicsObject* pObjectStart, IPhysicsObject* pObjectEnd, springparams_t* pParams )
{
	return new CPhysicsSpring(&world,static_cast<CPhysicsObject*>(pObjectStart),static_cast<CPhysicsObject*>(pObjectEnd),pParams);
}

void CPhysicsEnvironment::DestroySpring( IPhysicsSpring* pSpring )
{
	delete pSpring;
}

template<class Params>
static IPhysicsConstraint* CreateConstraint( CPhysicsEnvironment* env, IPhysicsObject* first, IPhysicsObject* second,
	IPhysicsConstraintGroup* group, const Params& params,
	void (CPhysicsConstraint::*init)(IPhysicsConstraintGroup*, const Params&) )
{
	CPhysicsObject* a = static_cast<CPhysicsObject*>(first);
	CPhysicsObject* b = static_cast<CPhysicsObject*>(second);
	if ( !a || !b || a == b || a->environment != env || b->environment != env )
		return nullptr;

	CPhysicsConstraint* constraint = new CPhysicsConstraint(env,a,b,ConstraintNone,nullptr,nullptr);
	(constraint->*init)(group,params);
	return constraint;
}

IPhysicsConstraint* CPhysicsEnvironment::CreateRagdollConstraint( IPhysicsObject* pReferenceObject, IPhysicsObject* pAttachedObject, IPhysicsConstraintGroup* pGroup, const constraint_ragdollparams_t& ragdoll )
{
	return CreateConstraint(this,pReferenceObject,pAttachedObject,pGroup,ragdoll,&CPhysicsConstraint::InitialiseRagdoll);
}

IPhysicsConstraint* CPhysicsEnvironment::CreateHingeConstraint( IPhysicsObject* pReferenceObject, IPhysicsObject* pAttachedObject, IPhysicsConstraintGroup* pGroup, const constraint_hingeparams_t& hinge )
{
	return CreateConstraint(this,pReferenceObject,pAttachedObject,pGroup,hinge,&CPhysicsConstraint::InitialiseHinge);
}

IPhysicsConstraint* CPhysicsEnvironment::CreateFixedConstraint( IPhysicsObject* pReferenceObject, IPhysicsObject* pAttachedObject, IPhysicsConstraintGroup* pGroup, const constraint_fixedparams_t& fixed )
{
	return CreateConstraint(this,pReferenceObject,pAttachedObject,pGroup,fixed,&CPhysicsConstraint::InitialiseFixed);
}

IPhysicsConstraint* CPhysicsEnvironment::CreateSlidingConstraint( IPhysicsObject* pReferenceObject, IPhysicsObject* pAttachedObject, IPhysicsConstraintGroup* pGroup, const constraint_slidingparams_t& sliding )
{
	return CreateConstraint(this,pReferenceObject,pAttachedObject,pGroup,sliding,&CPhysicsConstraint::InitialiseSliding);
}

IPhysicsConstraint* CPhysicsEnvironment::CreateBallsocketConstraint( IPhysicsObject* pReferenceObject, IPhysicsObject* pAttachedObject, IPhysicsConstraintGroup* pGroup, const constraint_ballsocketparams_t& ballsocket )
{
	return CreateConstraint(this,pReferenceObject,pAttachedObject,pGroup,ballsocket,&CPhysicsConstraint::InitialiseBallsocket);
}

IPhysicsConstraint* CPhysicsEnvironment::CreatePulleyConstraint( IPhysicsObject* pReferenceObject, IPhysicsObject* pAttachedObject, IPhysicsConstraintGroup* pGroup, const constraint_pulleyparams_t& pulley )
{
	if ( !(pulley.gearRatio > 0) )
		return nullptr;

	return CreateConstraint(this,pReferenceObject,pAttachedObject,pGroup,pulley,&CPhysicsConstraint::InitialisePulley);
}

IPhysicsConstraint* CPhysicsEnvironment::CreateLengthConstraint( IPhysicsObject* pReferenceObject, IPhysicsObject* pAttachedObject, IPhysicsConstraintGroup* pGroup, const constraint_lengthparams_t& length )
{
	return CreateConstraint(this,pReferenceObject,pAttachedObject,pGroup,length,&CPhysicsConstraint::InitialiseLength);
}

void CPhysicsEnvironment::DestroyConstraint( IPhysicsConstraint* pConstraint )
{
	CPhysicsConstraint* c = static_cast<CPhysicsConstraint*>(pConstraint);
	if ( !c )
		return;

	if ( notifyOnDelete )
	{
		if ( IPhysicsObject* o = c->GetReferenceObject() )
			o->Wake();

		if ( IPhysicsObject* o = c->GetAttachedObject() )
			o->Wake();
	}

	if ( simulating )
	{
		c->Deactivate();
		pendingConstraints.push_back(c);
	}
	else
	{
		delete c;
	}
}

IPhysicsConstraintGroup* CPhysicsEnvironment::CreateConstraintGroup( const constraint_groupparams_t& groupParams )
{
	CPhysicsConstraintGroup* group = new CPhysicsConstraintGroup;
	group->SetErrorParams(groupParams);
	return group;
}

void CPhysicsEnvironment::DestroyConstraintGroup( IPhysicsConstraintGroup* pGroup )
{
	delete static_cast<CPhysicsConstraintGroup*>(pGroup);
}

IPhysicsShadowController* CPhysicsEnvironment::CreateShadowController( IPhysicsObject* pObject, bool allowTranslation, bool allowRotation )
{
	CPhysicsShadowController* controller = new CPhysicsShadowController(static_cast<CPhysicsObject*>(pObject),allowTranslation,allowRotation);

	controllers.push_back(controller);
	return controller;
}

void CPhysicsEnvironment::DestroyShadowController( IPhysicsShadowController* pController )
{
	Erase( controllers, static_cast<CPhysicsShadowController*>(pController) );
	delete pController;
}

IPhysicsPlayerController* CPhysicsEnvironment::CreatePlayerController( IPhysicsObject* pObject )
{
	CPhysicsPlayerController* controller = new CPhysicsPlayerController(static_cast<CPhysicsObject*>(pObject));
	controllers.push_back(controller);
	return controller;
}

void CPhysicsEnvironment::DestroyPlayerController( IPhysicsPlayerController* pController )
{
	Erase( controllers, static_cast<CPhysicsPlayerController*>(pController) );
	delete pController;
}

IPhysicsMotionController* CPhysicsEnvironment::CreateMotionController( IMotionEvent* pHandler )
{
	CPhysicsMotionController* controller = new CPhysicsMotionController(pHandler);
	controllers.push_back(controller);
	return controller;
}

void CPhysicsEnvironment::DestroyMotionController( IPhysicsMotionController* pController )
{
	Erase( controllers, static_cast<CPhysicsMotionController*>(pController) );
	delete pController;
}

IPhysicsVehicleController* CPhysicsEnvironment::CreateVehicleController( IPhysicsObject* pVehicleBodyObject, const vehicleparams_t& params, unsigned int nVehicleType, IPhysicsGameTrace* pGameTrace )
{
	CPhysicsVehicleController* controller = new CPhysicsVehicleController(this,static_cast<CPhysicsObject*>(pVehicleBodyObject),params,nVehicleType,pGameTrace);

	controllers.push_back(controller);
	return controller;
}

void CPhysicsEnvironment::DestroyVehicleController( IPhysicsVehicleController* pController )
{
	Erase( controllers, static_cast<CPhysicsVehicleController*>(pController) );
	delete static_cast<CPhysicsVehicleController*>(pController);
}

void CPhysicsEnvironment::SetCollisionSolver( IPhysicsCollisionSolver* pSolver )
{
	contactListener.solver = pSolver;
}

void CPhysicsEnvironment::Simulate( float deltaTime )
{
	static ConVarRef wallbug( "sv_wallbug" );
	static bool warned = false;
	if ( ( !wallbug.IsValid() || !wallbug.GetBool() ) && !warned )
	{
		constexpr char warning[] = "You're using this in a branch of Source without the sv_wallbug convar either existing or disabled. This MUST exist and be set to 0 (disabled) for player movement to work correctly with VPhysics Rubikon!\n";
		Warning( warning );
		Log( warning );
		
		warned = true;

		if ( wallbug.IsValid() )
		{
			constexpr char fix[] = "I have the magical power to fix this problem for you. Setting \"sv_wallbug 0\"...\n";
			Warning( fix );
			Log( fix );
			
			wallbug.SetValue( 0 );
		}
	}

	if ( deltaTime == 0 )
		return;

	world.EnableAutoSleeping(vrn_sleep_auto.GetBool());
	world.continuousCollision = vrn_ccd.GetBool();
	std::stable_sort(controllers.begin(),controllers.end(),[](IVRnPhysicsController* a, IVRnPhysicsController* b)
	{
		return a->GetPriority() > b->GetPriority();
	});

	if ( vrn_singlestep.GetBool() )
	{
		if ( !singleStep )
			return;

		singleStep = false;
	}

	DeleteDeadObjects();
	UpdateGravityScale();
	if ( deltaTime > .0001f && deltaTime <= 1 )
	{
		deltaTime = std::min(deltaTime,.1f);
		const float dt = timestep > 0 ? timestep : deltaTime;
		contactListener.timestep = dt;
		if ( contactListener.events )
			contactListener.events->PostSimulationFrame();

		stepTime = nextFrameTime;
		simulationTime += deltaTime;
		int count = 0;
		if ( timestep > 0 )
		{
			// The world leads the requested clock by less than one tick.
			while ( simulationTime > nextFrameTime )
			{
				nextFrameTime += double(timestep);
				++count;
			}
		}
		else
		{
			stepTime = simulationTime - double(deltaTime);
			nextFrameTime = simulationTime;
			count = 1;
		}

		if ( count )
			RunSteps(count,dt);
	}

	if ( !queueDeletes )
		DeleteDeadObjects();

	VRnPhysicsDebugRenderer::GetInstance().RenderPhysicsSystem(world);
}

void CPhysicsEnvironment::UpdateControllers( float dt )
{
	auto pre = [&]( bool gravityFirst )
	{
		for ( size_t i = 0; i < controllers.size(); ++i )
		{
			if ( controllers[i]->WantsGravityFirst() == gravityFirst )
				controllers[i]->OnPreSimulate(dt);
		}
	};

	pre(false);
	gravityChanges.clear();
	RnVector3 gravity = world.gravity * dt;

	for ( RnBody* b : world.activeBodies )
	{
		if ( !b || b->type != RnBodyType::Dynamic || !b->GetGravityScale() )
			continue;

		RnVector3 delta = gravity * b->GetGravityScale();
		b->linearVelocity += delta;
		gravityChanges.push_back({b,delta});
	}

	pre(true);
	// A controller can change gravity scale or put a body to sleep.
	for ( auto [b,delta] : gravityChanges )
	{
		if ( b->type != RnBodyType::Static )
			b->linearVelocity -= delta;
	}
}

void CPhysicsEnvironment::RunSteps( int count, float dt )
{
	simulating = contactListener.deferred = true;
	int velocity = vrn_iterations_velocity.GetInt();
	int position = vrn_iterations_position.GetInt();

	for ( int i = 0; i < count; ++i )
	{
		++interpolationTick;

		for ( RnBody* body : world.activeBodies )
		{
			if ( CPhysicsObject* o = ObjectFromBody(body) )
				o->SaveInterpolationPose(interpolationTick);
		}

		UpdateControllers(dt);
		world.Step(dt,velocity,position);
		contactListener.CaptureVelocities();
		contactListener.ProcessFriction(dt);

		std::vector<CPhysicsConstraint*> broken;

		for ( RnListNode<RnJoint>* n = world.joints.next; n != &world.joints; n = n->next )
		{
			CPhysicsConstraint* c = static_cast<CPhysicsConstraint*>(static_cast<RnJoint*>(n)->userData);
			if ( c && c->PostSimulation(dt) )
				broken.push_back(c);
		}

		for ( CPhysicsConstraint* c : broken )
			NotifyConstraintDisabled(c);

		for ( size_t j = 0; j < controllers.size(); ++j )
			controllers[j]->OnPostSimulate(dt);

		stepTime += dt;
	}

	for ( RnBody* body : world.activeBodies )
	{
		if ( CPhysicsObject* o = ObjectFromBody(body) )
			o->SaveInterpolationEndPose();
	}

	contactListener.deferred = false;
	contactListener.FlushCallbacks();
	simulating = false;

	for ( RnBody* body : world.activeBodies )
	{
		if ( CPhysicsObject* o = ObjectFromBody(body) )
			o->PostSimulation(count*dt);
	}
}

bool CPhysicsEnvironment::IsInSimulation() const
{
	return simulating;
}

float CPhysicsEnvironment::GetSimulationTimestep() const
{
	return timestep;
}

void CPhysicsEnvironment::SetSimulationTimestep( float timestep )
{
	this->timestep = timestep;
	inverseTimestep = timestep ? 1/timestep : 0;
}

float CPhysicsEnvironment::GetSimulationTime() const
{
	return simulating ? stepTime : simulationTime;
}

void CPhysicsEnvironment::ResetSimulationClock()
{
	simulationTime = nextFrameTime = stepTime = 0;
}

float CPhysicsEnvironment::GetNextFrameTime() const
{
	return nextFrameTime;
}

void CPhysicsEnvironment::SetCollisionEventHandler( IPhysicsCollisionEvent* pCollisionEvents )
{
	contactListener.events = pCollisionEvents;
}

void CPhysicsEnvironment::SetObjectEventHandler( IPhysicsObjectEvent* pObjectEvents )
{
	(void)pObjectEvents;
}

void CPhysicsEnvironment::SetConstraintEventHandler( IPhysicsConstraintEvent* pConstraintEvents )
{
	constraintEvents = pConstraintEvents;
}

void CPhysicsEnvironment::SetQuickDelete( bool bQuick )
{
	notifyOnDelete = !bQuick;
}

int CPhysicsEnvironment::GetActiveObjectCount() const
{
	activeObjects.clear();
	auto append = [&]( RnBody* b )
	{
		if ( !b )
			return;

		CPhysicsObject* o = ObjectFromBody(b);
		if ( o && !(o->callbacks & 0x400) )
			activeObjects.PushBack(b);
	};

	if ( firstActiveQuery )
	{
		for ( RnListNode<RnBody>* n = world.bodies.next; n != &world.bodies; n = n->next )
			append(static_cast<RnBody*>(n));

		firstActiveQuery = false;
	}
	else
	{
		for ( RnBody* b : world.activeBodies )
			append(b);

		for ( RnBody* b : dirtyStaticBodies )
			append(b);
	}

	dirtyStaticBodies.clear();
	return activeObjects.Count();
}

void CPhysicsEnvironment::GetActiveObjects( IPhysicsObject** pOutputObjectList ) const
{
	for ( RnBody* b : activeObjects )
		*pOutputObjectList++ = ObjectFromBody(b);
}

const IPhysicsObject** CPhysicsEnvironment::GetObjectList( int* pOutputObjectCount ) const
{
	objectList.clear();

	for ( RnListNode<RnBody>* n = world.bodies.next; n != &world.bodies; n = n->next )
	{
		CPhysicsObject* object = ObjectFromBody(static_cast<RnBody*>(n));
		if ( object && !(object->callbacks & 0x400) )
			objectList.push_back(object);
	}

	if ( pOutputObjectCount )
		*pOutputObjectCount = int(objectList.size());

	return objectList.data();
}

bool CPhysicsEnvironment::TransferObject( IPhysicsObject* pObject, IPhysicsEnvironment* pDestinationEnvironment )
{
	AssertMsg(false,"VRnPhysicsEnvironment::TransferObject not implemented.");
	return true;
}

void CPhysicsEnvironment::CleanupDeleteList()
{
	DeleteDeadObjects();
}

void CPhysicsEnvironment::EnableDeleteQueue( bool enable )
{
	queueDeletes = enable;
}

bool CPhysicsEnvironment::Save( const physsaveparams_t& params )
{
	return VRnSaveRestore::s_SaveRestore.Save(params);
}

void CPhysicsEnvironment::PreRestore( const physprerestoreparams_t& params )
{
	VRnSaveRestore::s_SaveRestore.PreRestore(params);
}

bool CPhysicsEnvironment::Restore( const physrestoreparams_t& params )
{
	return VRnSaveRestore::s_SaveRestore.Restore(params);
}

void CPhysicsEnvironment::PostRestore()
{
	VRnSaveRestore::s_SaveRestore.PostRestore();
}

bool CPhysicsEnvironment::IsCollisionModelUsed( CPhysCollide* pCollide ) const
{
	return false;
}

void CPhysicsEnvironment::TraceRay( const Ray_t& ray, unsigned int fMask, IPhysicsTraceFilter* pTraceFilter, trace_t* pTrace )
{
}

void CPhysicsEnvironment::SweepCollideable( const CPhysCollide* pCollide, const Vector& vecAbsStart, const Vector& vecAbsEnd,
	const QAngle& vecAngles, unsigned int fMask, IPhysicsTraceFilter* pTraceFilter, trace_t* pTrace )
{
}

void CPhysicsEnvironment::GetPerformanceSettings( physics_performanceparams_t* pOutput ) const
{
	if ( pOutput )
		*pOutput = performance;
}

void CPhysicsEnvironment::SetPerformanceSettings( const physics_performanceparams_t* pSettings )
{
	if ( !pSettings )
		return;

	performance = *pSettings;
	performance.minFrictionMass = std::min(std::max(1.f,performance.minFrictionMass),50000.f);

	performance.maxFrictionMass = std::min(std::max(1.f,performance.maxFrictionMass),50000.f);
}

void CPhysicsEnvironment::ReadStats( physics_stats_t* pOutput )
{
	(void)pOutput;
}

void CPhysicsEnvironment::ClearStats()
{
}

unsigned int CPhysicsEnvironment::GetObjectSerializeSize( IPhysicsObject* pObject ) const
{
	return sizeof(vphysics_save_cphysicsobject_t);
}

void CPhysicsEnvironment::SerializeObjectToBuffer( IPhysicsObject* pObject, unsigned char* pBuffer, unsigned int bufferSize )
{
	if ( bufferSize < sizeof(vphysics_save_cphysicsobject_t) )
		return;

	// WriteToTemplate leaves the caller's name slot and padding intact.
	vphysics_save_cphysicsobject_t saved;
	std::memcpy(&saved,pBuffer,sizeof(saved));
	static_cast<CPhysicsObject*>(pObject)->WriteToTemplate(saved);
	std::memcpy(pBuffer,&saved,sizeof(saved));
}

IPhysicsObject* CPhysicsEnvironment::UnserializeObjectFromBuffer( void* pGameData, unsigned char* pBuffer, unsigned int bufferSize, bool enableCollisions )
{
	if ( bufferSize < sizeof(vphysics_save_cphysicsobject_t) )
		return nullptr;

	vphysics_save_cphysicsobject_t saved;
	std::memcpy(&saved,pBuffer,sizeof(saved));
	saved.hasShadowController = false;
	pBuffer[offsetof(vphysics_save_cphysicsobject_t,hasShadowController)] = 0;
	objectparams_t params = TemplateToParams(saved,nullptr,pGameData);
	CPhysicsObject* object = CreateObjectFromTemplate(this,saved,params);
	if ( object )
	{
		object->ReadFromTemplate(saved);
		if ( saved.collisionEnabled && enableCollisions )
			object->EnableCollisions(true);
	}

	return object;
}

void CPhysicsEnvironment::EnableConstraintNotify( bool bEnable )
{
	constraintNotify = bEnable;
}

void CPhysicsEnvironment::DebugCheckContacts()
{
}

CON_COMMAND( vrn_step, "If in single-step mode... do a step!" )
{
	singleStep = true;
}

void AddCollideShapes( RnBody* arg0, CPhysCollide const* arg1 )
{
	for ( size_t i = 0; i < arg1->hulls.size(); ++i )
	{
		if ( RnHullShape* shape = arg0->AddHull(arg1->hulls[i],RnDefaultMaterial,RnDefaultFilter,true) )
			shape->surfaceMaterials = arg1->GetHullMaterials(i);
	}

	for ( size_t i = 0; i < arg1->meshes.size(); ++i )
	{
		if ( RnMeshShape* shape = arg0->AddMesh(arg1->meshes[i],RnDefaultMaterial,RnDefaultFilter) )
			shape->surfaceMaterials = arg1->GetBVHMaterials(i);
	}
}

CON_COMMAND( vrn_dump_constants, "Dumps the constants used by Rubikon" )
{
	Msg("General\n");
	Msg("_______\n");
	Msg("  RN_LINEAR_SLOP: %g\n", RnGeometryMath::LinearSlop);
	Msg("  RN_ANGULAR_SLOP: %g\n", RnGeometryMath::Radians( 2 ));
	Msg("  RN_SPECULATIVE_DISTANCE: %g\n", 0.5f);
	Msg("Broadphase\n");
	Msg("__________\n");
	Msg("  RN_BOUNDS_EXTENSION: %g\n", 4.f);
	Msg("Narrowphase\n");
	Msg("___________\n");
	Msg("  RN_INVALID_FEATURE_PAIR: %d\n", -1);
	Msg("  RN_MAX_MANIFOLD_POINTS: %d\n", 4);
	Msg("  RN_MAX_MANIFOLDS: %d\n", 3);
	Msg("  RN_MAX_KMEANS_ITERATIONS: %d\n", 4);
	Msg("Dynamics\n");
	Msg("___________\n");
	Msg("  RN_POSITION_BAUMGARTE: %g\n", 0.1f);
	Msg("  RN_TOI_BAUMGARTE: %g\n", 0.7f);
	Msg("  RN_MAX_LINEAR_CORRECTION: %g\n", 8.f);
	Msg("  RN_MAX_ANGULAR_CORRECTION: %g\n", RnGeometryMath::Radians( 8 ));
	Msg("  RN_MAX_SUBSTEPS: %d\n", 4);
	Msg("  RN_MAX_TRANSLATION: %g\n", 80.f);
	Msg("  RN_MAX_ROTATION: %g\n", RnGeometryMath::HalfPi);
	Msg("  RN_RESTITUTION_THRESHOLD: %g\n", 40.f);
	Msg("  RN_MAX_GYROSCOPIC_ITERATIONS: %d\n", 2);
	Msg("  RN_CONTACT_MAX_MASS_RATIO: %g\n", 10.f);
	Msg("  RN_SOFT_CONTACT_FREQUENCY: %g\n", 15.f);
	Msg("  RN_SOFT_CONTACT_DAMPING_RATIO: %g\n", 10.f);
	Msg("  RN_TIME_TO_SLEEP: %g\n", 0.5f);
	Msg("  RN_LINEAR_SLEEP_TOLERANCE: %g\n", 0.4f);
	Msg("  RN_ANGULAR_SLEEP_TOLERANCE: %g\n", RnGeometryMath::Radians( 4 ));
	Msg("  RN_DEFAULT_SHAPE_DENSITY: %g\n", RnDefaultMaterial.density);
	Msg("  RN_MIN_BUOYANCY_VOLUME: %g\n", 0.000001f);
}

void CPhysicsEnvironment::PreSave()
{
	VRnSaveRestore::s_SaveRestore.PreSave();
}

void CPhysicsEnvironment::PostSave()
{
	VRnSaveRestore::s_SaveRestore.PostSave();
}

void CPhysicsEnvironment::UpdateGravityScale()
{
	float scale = vrn_gravity_scale.GetFloat();
	if ( scale == gravityScale )
		return;

	gravityScale = scale;
	world.gravity = alternateGravity * scale;

	for ( RnListNode<RnBody>* n = world.bodies.next; n != &world.bodies; n = n->next )
	{
		RnBody* b = static_cast<RnBody*>(n);
		if ( b->type != RnBodyType::Static && b->GetGravityScale() )
			b->WakeUp();
	}
}

IPhysicsShadowController* CPhysicsEnvironment::RestoreShadowController( const vphysics_save_cshadowcontroller_t& saved )
{
	CPhysicsShadowController* controller = new CPhysicsShadowController(saved);
	controllers.push_back(controller);
	return controller;
}

float CPhysicsEnvironment::GetInterpolationFraction() const
{
	if ( simulating || timestep <= 0 )
		return 1;

	return std::clamp( 1.0 - ( nextFrameTime - simulationTime ) * inverseTimestep, 0.0, 1.0 );
}

void CPhysicsEnvironment::GetAlternateGravity( Vector* arg0 ) const
{
}

float CPhysicsEnvironment::GetDeltaFrameTime( int arg0 ) const
{
	return arg0*timestep;
}

void CPhysicsEnvironment::ForceObjectsToSleep( IPhysicsObject** arg0, int arg1 )
{
	for ( int i = 0; i < arg1; ++i )
		arg0[i]->Sleep();
}

void CPhysicsEnvironment::SetPredicted( bool arg0 )
{
}

bool CPhysicsEnvironment::IsPredicted()
{
	return false;
}

void CPhysicsEnvironment::SetPredictionCommandNum( int arg0 )
{
}

int CPhysicsEnvironment::GetPredictionCommandNum()
{
	return 0;
}

void CPhysicsEnvironment::DoneReferencingPreviousCommands( int arg0 )
{
}

void CPhysicsEnvironment::ObjectTransferHandOver( CPhysicsObject* )
{
	AssertMsg(false,"VRnPhysicsEnvironment::ObjectTransferHandOver not implemented.");
}

void CPhysicsEnvironment::NotifyConstraintDisabled( CPhysicsConstraint* arg0 )
{
	if ( constraintNotify && constraintEvents )
		constraintEvents->ConstraintBroken(arg0);
}

void CPhysicsEnvironment::AddDirtyStaticBody( RnBody* arg0 )
{
	if ( !VectorContains( dirtyStaticBodies, arg0 ) )
	{
		dirtyStaticBodies.push_back( arg0 );
	}
}

void CPhysicsEnvironment::RemoveDirtyStaticBody( RnBody* arg0 )
{
	Erase( dirtyStaticBodies, arg0 );
}

CPhysicsEnvironment::CPhysicsEnvironment( tf::Executor* executor )
	: world(executor)
	, contactListener(&world)
{
	performance.Defaults();
	world.callbacks = &contactListener;
	world.EnableAutoSleeping(vrn_sleep_auto.GetBool());
	world.continuousCollision = vrn_ccd.GetBool();
	alternateGravity = world.gravity;
	UpdateGravityScale();
	dragController = new VRnPhysicsDragController(&world);
	controllers.push_back(dragController);
}

void CPhysicsEnvironment::DestroyCollideOnDeadObjectFlush( CPhysCollide* arg0 )
{
	if ( std::none_of(pendingDeletes.begin(),pendingDeletes.end(),[&](CPhysicsObject* o)
	{
		return o->GetCollide() == arg0;
	}) )
	{
		delete arg0;
	}
	else if ( !VectorContains( pendingCollides, arg0 ) )
	{
		pendingCollides.push_back(arg0);
	}
}

void CPhysicsEnvironment::RemoveBodyAndDeleteObject( CPhysicsObject* arg0 )
{
	delete arg0;
}

void CPhysicsEnvironment::DeleteDeadObjects()
{
	for ( size_t i = 0; i < pendingConstraints.size(); ++i )
		delete pendingConstraints[i];

	pendingConstraints.clear();

	for ( size_t i = 0; i < pendingDeletes.size(); ++i )
		RemoveBodyAndDeleteObject(pendingDeletes[i]);

	pendingDeletes.clear();

	for ( CPhysCollide* model : pendingCollides )
		delete model;

	pendingCollides.clear();
}

CPhysicsEnvironment::~CPhysicsEnvironment()
{
	contactListener.events = nullptr;
	constraintEvents = nullptr;
	queueDeletes = false;
	DeleteDeadObjects();
	std::vector<IVRnPhysicsController*> owned = std::move(controllers);

	for ( IVRnPhysicsController* controller : owned )
		delete controller;

	dragController = nullptr;
	DeleteDeadObjects();

	while ( world.bodyCount )
	{
		RnBody* body = static_cast<RnBody*>(world.bodies.next);
		if ( body->userData )
			delete ObjectFromBody(body);
		else
			world.RemoveBody(body);
	}

	world.callbacks = nullptr;
}
