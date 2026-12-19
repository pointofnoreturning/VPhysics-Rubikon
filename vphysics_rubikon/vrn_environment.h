//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#pragma once

#include <vector>
#include "rubikon/world.h"
#include "vrn_contact_listener.h"
#include "vrn_drag_controller.h"
#include "vphysics/performance.h"

#include "tier1/strtools.h"
#include "vphysics_interface.h"
#include "vphysics/constraints.h"
#include "vphysics/vehicles.h"

class IVDebugOverlay;
class CPhysicsObject;
class CPhysicsConstraint;
class RnBody;
class vphysics_save_cshadowcontroller_t;

class CPhysicsEnvironment final : public IPhysicsEnvironment
{
public:
	explicit CPhysicsEnvironment( tf::Executor* executor = nullptr );
	~CPhysicsEnvironment();

	void					SetDebugOverlay( CreateInterfaceFn debugOverlayFactory ) override;
	IVPhysicsDebugOverlay*	GetDebugOverlay() override;

	void					SetGravity( const Vector& gravityVector ) override;
	void					GetGravity( Vector* pGravityVector ) const override;

	void					SetAirDensity( float density ) override;
	float					GetAirDensity() const override;

	IPhysicsObject*			CreatePolyObject( const CPhysCollide* pCollisionModel, int materialIndex, const Vector& position, const QAngle& angles, objectparams_t* pParams ) override;
	IPhysicsObject*			CreatePolyObjectStatic( const CPhysCollide* pCollisionModel, int materialIndex, const Vector& position, const QAngle& angles, objectparams_t* pParams ) override;
	IPhysicsObject*			CreateSphereObject( float radius, int materialIndex, const Vector& position, const QAngle& angles, objectparams_t* pParams, bool isStatic ) override;
	void					DestroyObject( IPhysicsObject* pObject ) override;

	IPhysicsFluidController*	CreateFluidController( IPhysicsObject* pFluidObject, fluidparams_t* pParams ) override;
	void					DestroyFluidController( IPhysicsFluidController* pFluid ) override;

	IPhysicsSpring*			CreateSpring( IPhysicsObject* pObjectStart, IPhysicsObject* pObjectEnd, springparams_t* pParams ) override;
	void					DestroySpring( IPhysicsSpring* pSpring ) override;

	IPhysicsConstraint*		CreateRagdollConstraint( IPhysicsObject* pReferenceObject, IPhysicsObject* pAttachedObject, IPhysicsConstraintGroup* pGroup, const constraint_ragdollparams_t& ragdoll ) override;
	IPhysicsConstraint*		CreateHingeConstraint( IPhysicsObject* pReferenceObject, IPhysicsObject* pAttachedObject, IPhysicsConstraintGroup* pGroup, const constraint_hingeparams_t& hinge ) override;
	IPhysicsConstraint*		CreateFixedConstraint( IPhysicsObject* pReferenceObject, IPhysicsObject* pAttachedObject, IPhysicsConstraintGroup* pGroup, const constraint_fixedparams_t& fixed ) override;
	IPhysicsConstraint*		CreateSlidingConstraint( IPhysicsObject* pReferenceObject, IPhysicsObject* pAttachedObject, IPhysicsConstraintGroup* pGroup, const constraint_slidingparams_t& sliding ) override;
	IPhysicsConstraint*		CreateBallsocketConstraint( IPhysicsObject* pReferenceObject, IPhysicsObject* pAttachedObject, IPhysicsConstraintGroup* pGroup, const constraint_ballsocketparams_t& ballsocket ) override;
	IPhysicsConstraint*		CreatePulleyConstraint( IPhysicsObject* pReferenceObject, IPhysicsObject* pAttachedObject, IPhysicsConstraintGroup* pGroup, const constraint_pulleyparams_t& pulley ) override;
	IPhysicsConstraint*		CreateLengthConstraint( IPhysicsObject* pReferenceObject, IPhysicsObject* pAttachedObject, IPhysicsConstraintGroup* pGroup, const constraint_lengthparams_t& length ) override;
	void					DestroyConstraint( IPhysicsConstraint* pConstraint ) override;

	IPhysicsConstraintGroup*	CreateConstraintGroup( const constraint_groupparams_t& groupParams ) override;
	void					DestroyConstraintGroup( IPhysicsConstraintGroup* pGroup ) override;

	IPhysicsShadowController*	CreateShadowController( IPhysicsObject* pObject, bool allowTranslation, bool allowRotation ) override;
	void					DestroyShadowController( IPhysicsShadowController* pController ) override;

	IPhysicsPlayerController*	CreatePlayerController( IPhysicsObject* pObject ) override;
	void					DestroyPlayerController( IPhysicsPlayerController* pController ) override;

	IPhysicsMotionController*	CreateMotionController( IMotionEvent* pHandler ) override;
	void					DestroyMotionController( IPhysicsMotionController* pController ) override;

	IPhysicsVehicleController*	CreateVehicleController( IPhysicsObject* pVehicleBodyObject, const vehicleparams_t& params, unsigned int nVehicleType, IPhysicsGameTrace* pGameTrace ) override;
	void					DestroyVehicleController( IPhysicsVehicleController* pController ) override;

	void					SetCollisionSolver( IPhysicsCollisionSolver* pSolver ) override;

	void					Simulate( float deltaTime ) override;
	bool					IsInSimulation() const override;

	float					GetSimulationTimestep() const override;
	void					SetSimulationTimestep( float timestep ) override;

	float					GetSimulationTime() const override;
	void					ResetSimulationClock() override;
	float					GetNextFrameTime() const override;

	void					SetCollisionEventHandler( IPhysicsCollisionEvent* pCollisionEvents ) override;
	void					SetObjectEventHandler( IPhysicsObjectEvent* pObjectEvents ) override;
	void					SetConstraintEventHandler( IPhysicsConstraintEvent* pConstraintEvents ) override;

	void					SetQuickDelete( bool bQuick ) override;

	int						GetActiveObjectCount() const override;
	void					GetActiveObjects( IPhysicsObject** pOutputObjectList ) const override;
	const IPhysicsObject**	GetObjectList( int* pOutputObjectCount ) const override;
	bool					TransferObject( IPhysicsObject* pObject, IPhysicsEnvironment* pDestinationEnvironment ) override;

	void					CleanupDeleteList() override;
	void					EnableDeleteQueue( bool enable ) override;

	bool					Save( const physsaveparams_t& params ) override;
	void					PreRestore( const physprerestoreparams_t& params ) override;
	bool					Restore( const physrestoreparams_t& params ) override;
	void					PostRestore() override;

	bool					IsCollisionModelUsed( CPhysCollide* pCollide ) const override;

	void					TraceRay( const Ray_t& ray, unsigned int fMask, IPhysicsTraceFilter* pTraceFilter, trace_t* pTrace ) override;
	void					SweepCollideable( const CPhysCollide* pCollide, const Vector& vecAbsStart, const Vector& vecAbsEnd,
								const QAngle& vecAngles, unsigned int fMask, IPhysicsTraceFilter* pTraceFilter, trace_t* pTrace ) override;

	void					GetPerformanceSettings( physics_performanceparams_t* pOutput ) const override;
	void					SetPerformanceSettings( const physics_performanceparams_t* pSettings ) override;

	void					ReadStats( physics_stats_t* pOutput ) override;
	void					ClearStats() override;

	unsigned int			GetObjectSerializeSize( IPhysicsObject* pObject ) const override;
	void					SerializeObjectToBuffer( IPhysicsObject* pObject, unsigned char* pBuffer, unsigned int bufferSize ) override;
	IPhysicsObject*			UnserializeObjectFromBuffer( void* pGameData, unsigned char* pBuffer, unsigned int bufferSize, bool enableCollisions ) override;

	void					EnableConstraintNotify( bool bEnable ) override;
	void					DebugCheckContacts() override;

	void PreSave() override;
	void PostSave() override;
	void UpdateGravityScale();
	IPhysicsShadowController* RestoreShadowController( vphysics_save_cshadowcontroller_t const& arg0 );
	float GetInterpolationFraction() const;
	void GetAlternateGravity( Vector* arg0 ) const;
	float GetDeltaFrameTime( int arg0 ) const;
	void ForceObjectsToSleep( IPhysicsObject** arg0, int arg1 );
	void SetPredicted( bool arg0 );
	bool IsPredicted();
	void SetPredictionCommandNum( int arg0 );
	int GetPredictionCommandNum();
	void DoneReferencingPreviousCommands( int arg0 );
	void ObjectTransferHandOver( CPhysicsObject* arg0 );
	void NotifyConstraintDisabled( CPhysicsConstraint* arg0 );
	void AddDirtyStaticBody( RnBody* arg0 );
	void RemoveDirtyStaticBody( RnBody* arg0 );
	void DestroyCollideOnDeadObjectFlush( CPhysCollide* arg0 );
	void RemoveBodyAndDeleteObject( CPhysicsObject* arg0 );
	void DeleteDeadObjects();
	void RunSteps( int count, float dt );
	void UpdateControllers( float dt );

	bool simulating = false, queueDeletes = false, notifyOnDelete = false;
	float timestep = 1.f/60, inverseTimestep = 60;
	RnVector3 alternateGravity{};
	float gravityScale = 1;
	mutable std::vector<const IPhysicsObject*> objectList;
	mutable RnArray<RnBody*> activeObjects;
	RnWorld world;

	mutable std::vector<RnBody*> dirtyStaticBodies;
	std::vector<CPhysicsObject*> pendingDeletes;
	std::vector<CPhysicsConstraint*> pendingConstraints;
	std::vector<CPhysCollide*> pendingCollides;
	std::vector<IVRnPhysicsController*> controllers;
	struct GravityChange
	{
		RnBody* body;
		RnVector3 delta;
	};
	std::vector<GravityChange> gravityChanges;
	IVDebugOverlay* environmentOverlay = nullptr;
	VRnPhysicsContactListener contactListener;
	IPhysicsConstraintEvent* constraintEvents = nullptr;
	VRnPhysicsDragController* dragController;
	bool constraintNotify = false;
	double simulationTime = 0, nextFrameTime = 0, stepTime = 0;
	unsigned interpolationTick = 0;
	mutable bool firstActiveQuery = true;
	physics_performanceparams_t performance;
};

void AddCollideShapes( RnBody* arg0, CPhysCollide const* arg1 );
