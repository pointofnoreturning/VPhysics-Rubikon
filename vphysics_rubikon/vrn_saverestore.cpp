//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#include "vrn_saverestore.h"
#include "vrn_environment.h"
#include "vrn_surfaceprops.h"
#include "../game/shared/physics_saverestore.h"
#include <unordered_map>

VRnSaveRestore VRnSaveRestore::s_SaveRestore;
static CVPhysPtrSaveRestoreOps g_VPhysPtrSaveRestoreOps;
static CVPhysPtrUtlVectorSaveRestoreOps g_VPhysPtrUtlVectorSaveRestoreOps;
static std::unordered_map<unsigned long long,void*> s_KeyToPtr;
static CUtlVector<IPhysicsObject*> pendingCollisions;
static CUtlVector<IPhysicsConstraintGroup*> pendingGroups;

ISaveRestoreOps* GetPhysObjSaveRestoreOps( PhysInterfaceId_t )
{
	return &g_VPhysPtrSaveRestoreOps;
}

BEGIN_SIMPLE_DATADESC( vphysics_save_cphysicsobject_t )
	DEFINE_FIELD( sphereRadius, FIELD_FLOAT ),
	DEFINE_FIELD( isStatic, FIELD_BOOLEAN ),
	DEFINE_FIELD( collisionEnabled, FIELD_BOOLEAN ),
	DEFINE_FIELD( gravityEnabled, FIELD_BOOLEAN ),
	DEFINE_FIELD( dragEnabled, FIELD_BOOLEAN ),
	DEFINE_FIELD( motionEnabled, FIELD_BOOLEAN ),
	DEFINE_FIELD( isAsleep, FIELD_BOOLEAN ),
	DEFINE_FIELD( isTrigger, FIELD_BOOLEAN ),
	DEFINE_FIELD( asleepSinceCreation, FIELD_BOOLEAN ),
	DEFINE_FIELD( hasTouchedDynamic, FIELD_BOOLEAN ),
	DEFINE_CUSTOM_FIELD( materialIndex, s_SurfaceProps.GetMaterialIndexDataOps() ),
	DEFINE_FIELD( mass, FIELD_FLOAT ),
	DEFINE_FIELD( rotInertia, FIELD_VECTOR ),
	DEFINE_FIELD( speedDamping, FIELD_FLOAT ),
	DEFINE_FIELD( rotSpeedDamping, FIELD_FLOAT ),
	DEFINE_FIELD( massCenterOverride, FIELD_VECTOR ),
	DEFINE_FIELD( callbacks, FIELD_INTEGER ),
	DEFINE_FIELD( gameFlags, FIELD_INTEGER ),
	DEFINE_FIELD( contentsMask, FIELD_INTEGER ),
	DEFINE_FIELD( volume, FIELD_FLOAT ),
	DEFINE_FIELD( dragCoefficient, FIELD_FLOAT ),
	DEFINE_FIELD( angDragCoefficient, FIELD_FLOAT ),
	DEFINE_FIELD( hasShadowController, FIELD_BOOLEAN ),
	DEFINE_FIELD( origin, FIELD_POSITION_VECTOR ),
	DEFINE_FIELD( angles, FIELD_VECTOR ),
	DEFINE_FIELD( velocity, FIELD_VECTOR ),
	DEFINE_FIELD( angVelocity, FIELD_VECTOR ),
	DEFINE_FIELD( collideType, FIELD_SHORT ),
	DEFINE_FIELD( gameIndex, FIELD_SHORT ),
	DEFINE_FIELD( hingeAxis, FIELD_INTEGER ),
END_DATADESC()

BEGIN_SIMPLE_DATADESC( vphysics_save_shadowcontrolparams_t )
	DEFINE_FIELD( targetPosition, FIELD_POSITION_VECTOR ),
	DEFINE_FIELD( targetRotation, FIELD_VECTOR ),
	DEFINE_FIELD( maxSpeed, FIELD_FLOAT ),
	DEFINE_FIELD( maxDampSpeed, FIELD_FLOAT ),
	DEFINE_FIELD( maxAngular, FIELD_FLOAT ),
	DEFINE_FIELD( maxDampAngular, FIELD_FLOAT ),
	DEFINE_FIELD( dampFactor, FIELD_FLOAT ),
	DEFINE_FIELD( teleportDistance, FIELD_FLOAT ),
END_DATADESC()

BEGIN_SIMPLE_DATADESC( vphysics_save_cshadowcontroller_t )
	DEFINE_FIELD( secondsToArrival, FIELD_FLOAT ),
	DEFINE_ARRAY( saveRot.value, FIELD_FLOAT, 3 ),
	DEFINE_ARRAY( savedRI.value, FIELD_FLOAT, 3 ),
	DEFINE_ARRAY( currentSpeed.value, FIELD_FLOAT, 3 ),
	DEFINE_FIELD( savedMass, FIELD_FLOAT ),
	DEFINE_FIELD( savedFlags, FIELD_INTEGER ),
	DEFINE_CUSTOM_FIELD( savedMaterial, s_SurfaceProps.GetMaterialIndexDataOps() ),
	DEFINE_FIELD( enable, FIELD_BOOLEAN ),
	DEFINE_FIELD( allowPhysicsMovement, FIELD_BOOLEAN ),
	DEFINE_FIELD( allowPhysicsRotation, FIELD_BOOLEAN ),
	DEFINE_FIELD( isPhysicallyControlled, FIELD_BOOLEAN ),
	DEFINE_EMBEDDED_OVERRIDE( shadowParams, vphysics_save_shadowcontrolparams_t ),
END_DATADESC()

BEGIN_SIMPLE_DATADESC( vphysics_save_motioncontroller_t )
	DEFINE_CUSTOM_FIELD( m_objectList, &g_VPhysPtrUtlVectorSaveRestoreOps ),
	DEFINE_FIELD( m_nPriority, FIELD_INTEGER ),
END_DATADESC()

BEGIN_SIMPLE_DATADESC( vphysics_save_cphysicsspring_t )
	DEFINE_FIELD( constant, FIELD_FLOAT ),
	DEFINE_FIELD( naturalLength, FIELD_FLOAT ),
	DEFINE_FIELD( damping, FIELD_FLOAT ),
	DEFINE_FIELD( relativeDamping, FIELD_FLOAT ),
	DEFINE_FIELD( startPosition, FIELD_VECTOR ),
	DEFINE_FIELD( endPosition, FIELD_VECTOR ),
	DEFINE_FIELD( useLocalPositions, FIELD_BOOLEAN ),
	DEFINE_FIELD( onlyStretch, FIELD_BOOLEAN ),
	DEFINE_CUSTOM_FIELD( pObjStart, &g_VPhysPtrSaveRestoreOps ),
	DEFINE_CUSTOM_FIELD( pObjEnd, &g_VPhysPtrSaveRestoreOps ),
END_DATADESC()

BEGIN_SIMPLE_DATADESC( vphysics_save_cphysicsconstraintgroup_t )
	DEFINE_FIELD( isActive, FIELD_BOOLEAN ),
	DEFINE_FIELD( additionalIterations, FIELD_INTEGER ),
	DEFINE_FIELD( minErrorTicks, FIELD_INTEGER ),
	DEFINE_FIELD( errorTolerance, FIELD_FLOAT ),
END_DATADESC()

BEGIN_SIMPLE_DATADESC( vphysics_save_cphysicsconstraint_t )
	DEFINE_FIELD( constraintType, FIELD_INTEGER ),
	DEFINE_CUSTOM_FIELD( pGroup, &g_VPhysPtrSaveRestoreOps ),
	DEFINE_CUSTOM_FIELD( pObjReference, &g_VPhysPtrSaveRestoreOps ),
	DEFINE_CUSTOM_FIELD( pObjAttached, &g_VPhysPtrSaveRestoreOps ),
END_DATADESC()

BEGIN_SIMPLE_DATADESC( vphysics_save_constraintbreakable_t )
	DEFINE_FIELD( strength, FIELD_FLOAT ),
	DEFINE_FIELD( forceLimit, FIELD_FLOAT ),
	DEFINE_FIELD( torqueLimit, FIELD_FLOAT ),
	DEFINE_ARRAY( bodyMassScale, FIELD_FLOAT, 2 ),
	DEFINE_FIELD( isActive, FIELD_BOOLEAN ),
END_DATADESC()

BEGIN_SIMPLE_DATADESC( vphysics_save_constraintaxislimit_t )
	DEFINE_FIELD( minRotation, FIELD_FLOAT ),
	DEFINE_FIELD( maxRotation, FIELD_FLOAT ),
	DEFINE_FIELD( angularVelocity, FIELD_FLOAT ),
	DEFINE_FIELD( torque, FIELD_FLOAT ),
END_DATADESC()

BEGIN_SIMPLE_DATADESC( vphysics_save_constraintfixed_t )
	DEFINE_ARRAY( attachedRefXform, FIELD_FLOAT, 12 ),
	DEFINE_EMBEDDED_OVERRIDE( constraint, vphysics_save_constraintbreakable_t ),
END_DATADESC()

BEGIN_SIMPLE_DATADESC( vphysics_save_constrainthinge_t )
	DEFINE_FIELD( worldPosition, FIELD_POSITION_VECTOR ),
	DEFINE_FIELD( worldAxisDirection, FIELD_VECTOR ),
	DEFINE_EMBEDDED_OVERRIDE( constraint, vphysics_save_constraintbreakable_t ),
	DEFINE_EMBEDDED_OVERRIDE( hingeAxis, vphysics_save_constraintaxislimit_t ),
END_DATADESC()

BEGIN_SIMPLE_DATADESC( vphysics_save_constraintsliding_t )
	DEFINE_ARRAY( attachedRefXform, FIELD_FLOAT, 12 ),
	DEFINE_FIELD( slideAxisRef, FIELD_VECTOR ),
	DEFINE_FIELD( limitMin, FIELD_FLOAT ),
	DEFINE_FIELD( limitMax, FIELD_FLOAT ),
	DEFINE_FIELD( friction, FIELD_FLOAT ),
	DEFINE_FIELD( velocity, FIELD_FLOAT ),
	DEFINE_EMBEDDED_OVERRIDE( constraint, vphysics_save_constraintbreakable_t ),
END_DATADESC()

BEGIN_SIMPLE_DATADESC( vphysics_save_constraintpulley_t )
	DEFINE_ARRAY( pulleyPosition, FIELD_POSITION_VECTOR, 2 ),
	DEFINE_ARRAY( objectPosition, FIELD_VECTOR, 2 ),
	DEFINE_FIELD( totalLength, FIELD_FLOAT ),
	DEFINE_FIELD( gearRatio, FIELD_FLOAT ),
	DEFINE_FIELD( isRigid, FIELD_BOOLEAN ),
	DEFINE_EMBEDDED_OVERRIDE( constraint, vphysics_save_constraintbreakable_t ),
END_DATADESC()

BEGIN_SIMPLE_DATADESC( vphysics_save_constraintlength_t )
	DEFINE_ARRAY( objectPosition, FIELD_VECTOR, 2 ),
	DEFINE_FIELD( totalLength, FIELD_FLOAT ),
	DEFINE_FIELD( minLength, FIELD_FLOAT ),
	DEFINE_EMBEDDED_OVERRIDE( constraint, vphysics_save_constraintbreakable_t ),
END_DATADESC()

BEGIN_SIMPLE_DATADESC( vphysics_save_constraintballsocket_t )
	DEFINE_ARRAY( constraintPosition, FIELD_VECTOR, 2 ),
	DEFINE_EMBEDDED_OVERRIDE( constraint, vphysics_save_constraintbreakable_t ),
END_DATADESC()

BEGIN_SIMPLE_DATADESC( vphysics_save_constraintragdoll_t )
	DEFINE_EMBEDDED_OVERRIDE( constraint, vphysics_save_constraintbreakable_t ),
	DEFINE_ARRAY( constraintToReference, FIELD_FLOAT, 12 ),
	DEFINE_ARRAY( constraintToAttached, FIELD_FLOAT, 12 ),
	DEFINE_EMBEDDED_OVERRIDE( axes[0], vphysics_save_constraintaxislimit_t ),
	DEFINE_EMBEDDED_OVERRIDE( axes[1], vphysics_save_constraintaxislimit_t ),
	DEFINE_EMBEDDED_OVERRIDE( axes[2], vphysics_save_constraintaxislimit_t ),
	DEFINE_FIELD( onlyAngularLimits, FIELD_BOOLEAN ),
	DEFINE_FIELD( isActive, FIELD_BOOLEAN ),
	DEFINE_FIELD( useClockwiseRotations, FIELD_BOOLEAN ),
END_DATADESC()

BEGIN_SIMPLE_DATADESC( vphysics_save_cvehiclecontroller_t )
	DEFINE_CUSTOM_FIELD( m_pCarBody, &g_VPhysPtrSaveRestoreOps ),
	DEFINE_FIELD( m_wheelCount, FIELD_INTEGER ),
	DEFINE_EMBEDDED( m_vehicleData ),
	DEFINE_EMBEDDED( m_currentState ),
	DEFINE_FIELD( m_wheelCount, FIELD_INTEGER ),
	DEFINE_FIELD( m_bodyMass, FIELD_FLOAT ),
	DEFINE_FIELD( m_totalWheelMass, FIELD_FLOAT ),
	DEFINE_FIELD( m_gravityLength, FIELD_FLOAT ),
	DEFINE_FIELD( m_torqueScale, FIELD_FLOAT ),
	DEFINE_PHYSPTR_ARRAY( m_pWheels ),
	DEFINE_ARRAY( m_wheelPosition_Bs, FIELD_VECTOR, 8 ),
	DEFINE_ARRAY( m_tracePosition_Bs, FIELD_VECTOR, 8 ),
	DEFINE_FIELD( m_vehicleFlags, FIELD_INTEGER ),
	DEFINE_FIELD( m_nTireType, FIELD_INTEGER ),
	DEFINE_FIELD( m_nVehicleType, FIELD_INTEGER ),
	DEFINE_FIELD( m_bTraceData, FIELD_BOOLEAN ),
	DEFINE_FIELD( m_bOccupied, FIELD_BOOLEAN ),
	DEFINE_FIELD( m_bEngineDisable, FIELD_BOOLEAN ),
	DEFINE_ARRAY( m_flVelocity, FIELD_FLOAT, 3 ),
END_DATADESC()

BEGIN_SIMPLE_DATADESC( vehicle_operatingparams_t )
	DEFINE_FIELD( speed, FIELD_FLOAT ),
	DEFINE_FIELD( engineRPM, FIELD_FLOAT ),
	DEFINE_FIELD( gear, FIELD_INTEGER ),
	DEFINE_FIELD( boostDelay, FIELD_FLOAT ),
	DEFINE_FIELD( boostTimeLeft, FIELD_INTEGER ),
	DEFINE_FIELD( skidSpeed, FIELD_FLOAT ),
	DEFINE_CUSTOM_FIELD( skidMaterial, s_SurfaceProps.GetMaterialIndexDataOps() ),
	DEFINE_FIELD( steeringAngle, FIELD_FLOAT ),
	DEFINE_FIELD( wheelsInContact, FIELD_INTEGER ),
	DEFINE_FIELD( wheelsNotInContact, FIELD_INTEGER ),
	DEFINE_FIELD( isTorqueBoosting, FIELD_BOOLEAN ),
END_DATADESC()

BEGIN_SIMPLE_DATADESC( vehicle_bodyparams_t )
	DEFINE_FIELD( massCenterOverride, FIELD_VECTOR ),
	DEFINE_FIELD( massOverride, FIELD_FLOAT ),
	DEFINE_FIELD( addGravity, FIELD_FLOAT ),
	DEFINE_FIELD( maxAngularVelocity, FIELD_FLOAT ),
	DEFINE_FIELD( tiltForce, FIELD_FLOAT ),
	DEFINE_FIELD( tiltForceHeight, FIELD_FLOAT ),
	DEFINE_FIELD( counterTorqueFactor, FIELD_FLOAT ),
	DEFINE_FIELD( keepUprightTorque, FIELD_FLOAT ),
END_DATADESC()

BEGIN_SIMPLE_DATADESC( vehicle_wheelparams_t )
	DEFINE_FIELD( radius, FIELD_FLOAT ),
	DEFINE_FIELD( mass, FIELD_FLOAT ),
	DEFINE_FIELD( inertia, FIELD_FLOAT ),
	DEFINE_FIELD( damping, FIELD_FLOAT ),
	DEFINE_FIELD( rotdamping, FIELD_FLOAT ),
	DEFINE_FIELD( frictionScale, FIELD_FLOAT ),
	DEFINE_CUSTOM_FIELD( materialIndex, s_SurfaceProps.GetMaterialIndexDataOps() ),
	DEFINE_CUSTOM_FIELD( brakeMaterialIndex, s_SurfaceProps.GetMaterialIndexDataOps() ),
	DEFINE_CUSTOM_FIELD( skidMaterialIndex, s_SurfaceProps.GetMaterialIndexDataOps() ),
	DEFINE_FIELD( springAdditionalLength, FIELD_FLOAT ),
END_DATADESC()

BEGIN_SIMPLE_DATADESC( vehicle_suspensionparams_t )
	DEFINE_FIELD( springConstant, FIELD_FLOAT ),
	DEFINE_FIELD( springDamping, FIELD_FLOAT ),
	DEFINE_FIELD( stabilizerConstant, FIELD_FLOAT ),
	DEFINE_FIELD( springDampingCompression, FIELD_FLOAT ),
	DEFINE_FIELD( maxBodyForce, FIELD_FLOAT ),
END_DATADESC()

BEGIN_SIMPLE_DATADESC( vehicle_axleparams_t )
	DEFINE_FIELD( offset, FIELD_VECTOR ),
	DEFINE_FIELD( wheelOffset, FIELD_VECTOR ),
	DEFINE_FIELD( raytraceCenterOffset, FIELD_VECTOR ),
	DEFINE_FIELD( raytraceOffset, FIELD_VECTOR ),
	DEFINE_EMBEDDED( wheels ),
	DEFINE_EMBEDDED( suspension ),
	DEFINE_FIELD( torqueFactor, FIELD_FLOAT ),
	DEFINE_FIELD( brakeFactor, FIELD_FLOAT ),
END_DATADESC()

BEGIN_SIMPLE_DATADESC( vehicle_steeringparams_t )
	DEFINE_FIELD( degreesSlow, FIELD_FLOAT ),
	DEFINE_FIELD( degreesFast, FIELD_FLOAT ),
	DEFINE_FIELD( degreesBoost, FIELD_FLOAT ),
	DEFINE_FIELD( steeringRateSlow, FIELD_FLOAT ),
	DEFINE_FIELD( steeringRateFast, FIELD_FLOAT ),
	DEFINE_FIELD( steeringRestRateSlow, FIELD_FLOAT ),
	DEFINE_FIELD( steeringRestRateFast, FIELD_FLOAT ),
	DEFINE_FIELD( throttleSteeringRestRateFactor, FIELD_FLOAT ),
	DEFINE_FIELD( boostSteeringRestRateFactor, FIELD_FLOAT ),
	DEFINE_FIELD( boostSteeringRateFactor, FIELD_FLOAT ),
	DEFINE_FIELD( steeringExponent, FIELD_FLOAT ),
	DEFINE_FIELD( speedSlow, FIELD_FLOAT ),
	DEFINE_FIELD( speedFast, FIELD_FLOAT ),
	DEFINE_FIELD( turnThrottleReduceSlow, FIELD_FLOAT ),
	DEFINE_FIELD( turnThrottleReduceFast, FIELD_FLOAT ),
	DEFINE_FIELD( powerSlideAccel, FIELD_FLOAT ),
	DEFINE_FIELD( brakeSteeringRateFactor, FIELD_FLOAT ),
	DEFINE_FIELD( isSkidAllowed, FIELD_BOOLEAN ),
	DEFINE_FIELD( dustCloud, FIELD_BOOLEAN ),
END_DATADESC()

BEGIN_SIMPLE_DATADESC( vehicle_engineparams_t )
	DEFINE_FIELD( horsepower, FIELD_FLOAT ),
	DEFINE_FIELD( maxSpeed, FIELD_FLOAT ),
	DEFINE_FIELD( maxRevSpeed, FIELD_FLOAT ),
	DEFINE_FIELD( maxRPM, FIELD_FLOAT ),
	DEFINE_FIELD( axleRatio, FIELD_FLOAT ),
	DEFINE_FIELD( throttleTime, FIELD_FLOAT ),
	DEFINE_FIELD( maxRPM, FIELD_FLOAT ),
	DEFINE_FIELD( isAutoTransmission, FIELD_BOOLEAN ),
	DEFINE_FIELD( gearCount, FIELD_INTEGER ),
	DEFINE_ARRAY( gearRatio, FIELD_FLOAT, 6 ),
	DEFINE_FIELD( shiftUpRPM, FIELD_FLOAT ),
	DEFINE_FIELD( shiftDownRPM, FIELD_FLOAT ),
	DEFINE_FIELD( boostForce, FIELD_FLOAT ),
	DEFINE_FIELD( boostDuration, FIELD_FLOAT ),
	DEFINE_FIELD( boostDelay, FIELD_FLOAT ),
	DEFINE_FIELD( boostMaxSpeed, FIELD_FLOAT ),
	DEFINE_FIELD( autobrakeSpeedGain, FIELD_FLOAT ),
	DEFINE_FIELD( autobrakeSpeedFactor, FIELD_FLOAT ),
	DEFINE_FIELD( torqueBoost, FIELD_BOOLEAN ),
END_DATADESC()

BEGIN_SIMPLE_DATADESC( vehicleparams_t )
	DEFINE_FIELD( axleCount, FIELD_INTEGER ),
	DEFINE_FIELD( wheelsPerAxle, FIELD_INTEGER ),
	DEFINE_EMBEDDED( body ),
	DEFINE_EMBEDDED_ARRAY( axles, 4 ),
	DEFINE_EMBEDDED( engine ),
	DEFINE_EMBEDDED( steering ),
END_DATADESC()

static void ResetVPhysPtrTables()
{
	s_KeyToPtr.clear();
}

static void* LookupPtrAssociation( unsigned long long key )
{
	if ( !key )
		return nullptr;

	auto it = s_KeyToPtr.find(key);
	if ( it != s_KeyToPtr.end() )
		return it->second;

	Warning("Failed to resolve saved physics pointer 0x%llx.\n",key);
	return nullptr;
}

static void WriteKey( ISave* save, const void* ptr )
{
	unsigned long long key = reinterpret_cast<unsigned long long>(ptr);
	save->WriteData(reinterpret_cast<const char*>(&key),sizeof(key));
}

static unsigned long long ReadKey( IRestore* restore )
{
	unsigned long long key = 0;
	restore->ReadData(reinterpret_cast<char*>(&key),sizeof(key),0);
	return key;
}

void CVPhysPtrSaveRestoreOps::Save( const SaveRestoreFieldInfo_t& field, ISave* save )
{
	const char* bytes = static_cast<const char*>(field.pField);
	for ( int i = 0; i < field.pTypeDesc->fieldSize; ++i )
		save->WriteData(bytes + i * sizeof(void*),sizeof(void*));
}

void CVPhysPtrSaveRestoreOps::Restore( const SaveRestoreFieldInfo_t& field, IRestore* restore )
{
	char* bytes = static_cast<char*>(field.pField);
	for ( int i = 0; i < field.pTypeDesc->fieldSize; ++i )
	{
		void* ptr = LookupPtrAssociation(ReadKey(restore));
		memcpy(bytes + i * sizeof(ptr),&ptr,sizeof(ptr));
	}
}

void CVPhysPtrUtlVectorSaveRestoreOps::Save( const SaveRestoreFieldInfo_t& field, ISave* save )
{
	CUtlVector<IPhysicsObject*>& objects = *static_cast<CUtlVector<IPhysicsObject*>*>(field.pField);
	int count = objects.Count();
	save->WriteInt(&count);
	for ( int i = 0; i < count; ++i )
		WriteKey(save,objects[i]);
}

void CVPhysPtrUtlVectorSaveRestoreOps::Restore( const SaveRestoreFieldInfo_t& field, IRestore* restore )
{
	CUtlVector<IPhysicsObject*>& objects = *static_cast<CUtlVector<IPhysicsObject*>*>(field.pField);
	int count = 0;
	restore->ReadInt(&count);
	for ( int i = 0; i < count; ++i )
		objects.AddToTail(static_cast<IPhysicsObject*>(LookupPtrAssociation(ReadKey(restore))));
}

void CVPhysPtrSaveRestoreOps::PreSave()
{
	ResetVPhysPtrTables();
}

void CVPhysPtrSaveRestoreOps::PostSave()
{
	ResetVPhysPtrTables();
}

void CVPhysPtrSaveRestoreOps::PreRestore()
{
	ResetVPhysPtrTables();
}

void CVPhysPtrSaveRestoreOps::PostRestore()
{
	ResetVPhysPtrTables();
}

void VRnSaveRestore::PreSave()
{
	g_VPhysPtrSaveRestoreOps.PreSave();
}

void VRnSaveRestore::PostSave()
{
	g_VPhysPtrSaveRestoreOps.PostSave();
}

void VRnSaveRestore::PreRestore( const physprerestoreparams_t& params )
{
	g_VPhysPtrSaveRestoreOps.PreRestore();
	for ( int i = 0; i < params.recreatedObjectCount; ++i )
	{
		const physrecreateparams_t& entry = params.recreatedObjectList[i];
		if ( entry.pOldObject && entry.pNewObject )
			s_KeyToPtr[reinterpret_cast<unsigned long long>(entry.pOldObject)] = entry.pNewObject;
	}
}

static void PostRestorePhysicsObject()
{
	for ( int i = 0; i < pendingCollisions.Count(); ++i )
		pendingCollisions[i]->EnableCollisions(true);

	pendingCollisions.Purge();
}

static void PostRestorePhysicsConstraintGroup()
{
	for ( int i = 0; i < pendingGroups.Count(); ++i )
		pendingGroups[i]->Activate();

	pendingGroups.Purge();
}

void VRnSaveRestore::PostRestore()
{
	g_VPhysPtrSaveRestoreOps.PostRestore();
	PostRestorePhysicsObject();
	PostRestorePhysicsConstraintGroup();
}

static bool SavePhysicsShadowController( const physsaveparams_t& p, IPhysicsShadowController* controller )
{
	vphysics_save_cshadowcontroller_t saved{};
	static_cast<CPhysicsShadowController*>(controller)->WriteToTemplate(saved);
	p.pSave->WriteAll(&saved);
	return true;
}

static bool SavePhysicsObject( const physsaveparams_t& p, CPhysicsObject* object )
{
	vphysics_save_cphysicsobject_t saved{};
	object->WriteToTemplate(saved);
	p.pSave->WriteAll(&saved);
	if ( saved.hasShadowController )
		SavePhysicsShadowController(p,saved.shadow);

	return true;
}

objectparams_t TemplateToParams( vphysics_save_cphysicsobject_t& saved, const char* name, void* gameData )
{
	objectparams_t params{};
	params.massCenterOverride = saved.massCenterOverride == vec3_origin
		? nullptr
		: &saved.massCenterOverride;
	params.mass = saved.mass;
	params.inertia = 1;
	params.damping = saved.speedDamping;
	params.rotdamping = saved.rotSpeedDamping;
	params.pName = name;
	params.pGameData = gameData;
	params.volume = saved.volume;
	params.dragCoefficient = saved.dragCoefficient;
	params.enableCollisions = saved.collisionEnabled;
	return params;
}

CPhysicsObject* CreateObjectFromTemplate( IPhysicsEnvironment* env, const vphysics_save_cphysicsobject_t& saved, objectparams_t& params )
{
	IPhysicsObject* result = nullptr;
	if ( saved.collideType == 2 )
	{
		result = env->CreateSphereObject(saved.sphereRadius,saved.materialIndex,saved.origin,saved.angles,&params,saved.isStatic);
	}
	else if ( saved.isStatic )
	{
		result = env->CreatePolyObjectStatic(saved.collide,saved.materialIndex,saved.origin,saved.angles,&params);
	}
	else
	{
		result = env->CreatePolyObject(saved.collide,saved.materialIndex,saved.origin,saved.angles,&params);
	}

	return static_cast<CPhysicsObject*>(result);
}

static IPhysicsShadowController* RestorePhysicsShadowControllerInternal( const physrestoreparams_t& p, CPhysicsObject* object )
{
	vphysics_save_cshadowcontroller_t saved{};
	p.pRestore->ReadAll(&saved);
	saved.object = object;
	return static_cast<CPhysicsEnvironment*>(p.pEnvironment)->RestoreShadowController(saved);
}

static bool RestorePhysicsObject( const physrestoreparams_t& p )
{
	vphysics_save_cphysicsobject_t saved{};
	p.pRestore->ReadAll(&saved);
	saved.collide = p.pCollisionModel;
	saved.name = p.pName;
	objectparams_t params = TemplateToParams(saved,p.pName,p.pGameData);
	CPhysicsObject* object = CreateObjectFromTemplate(p.pEnvironment,saved,params);
	*p.ppObject = object;
	if ( !object )
	{
		Warning("VPhysics Rubikon: Failed to restore physics object %s.\n",p.pName ? p.pName : "");
		if ( saved.hasShadowController )
		{
			vphysics_save_cshadowcontroller_t discarded{};
			p.pRestore->ReadAll(&discarded);
		}

		return false;
	}

	bool enable = saved.collisionEnabled;
	saved.collisionEnabled = false;
	object->ReadFromTemplate(saved);
	if ( enable )
		pendingCollisions.AddToTail(object);

	if ( saved.hasShadowController )
		object->SetShadowController(RestorePhysicsShadowControllerInternal(p,object));

	return true;
}

static bool SavePhysicsSpring( const physsaveparams_t& p, CPhysicsSpring* spring )
{
	vphysics_save_cphysicsspring_t saved{};
	spring->WriteToTemplate(saved);
	p.pSave->WriteAll(&saved);
	return true;
}

static bool RestorePhysicsSpring( const physrestoreparams_t& p )
{
	vphysics_save_cphysicsspring_t saved{};
	p.pRestore->ReadAll(&saved);
	if ( saved.pObjStart && saved.pObjEnd )
		*p.ppObject = p.pEnvironment->CreateSpring(saved.pObjStart,saved.pObjEnd,&saved);
	else
		DevMsg("Failed to restore spring enpoints\n");

	return true;
}

static bool SavePhysicsConstraintGroup( const physsaveparams_t& p, CPhysicsConstraintGroup* group )
{
	vphysics_save_cphysicsconstraintgroup_t saved{};
	group->WriteToTemplate(saved);
	p.pSave->WriteAll(&saved);
	return true;
}

static bool RestorePhysicsConstraintGroup( const physrestoreparams_t& p )
{
	vphysics_save_cphysicsconstraintgroup_t saved{};
	p.pRestore->ReadAll(&saved);
	if ( !saved.minErrorTicks && saved.errorTolerance == 0 )
	{
		saved.minErrorTicks = 15;
		saved.errorTolerance = 3;
	}

	IPhysicsConstraintGroup* group = p.pEnvironment->CreateConstraintGroup(saved);
	*p.ppObject = group;
	if ( group && saved.isActive )
		pendingGroups.AddToTail(group);

	return true;
}

static bool SavePhysicsConstraint( const physsaveparams_t& p, CPhysicsConstraint* constraint )
{
	vphysics_save_cphysicsconstraint_t header{};
	vphysics_save_constraint_t params;
	constraint->WriteToTemplate(header,params);
	p.pSave->WriteAll(&header);
	if ( !header.pObjReference || !header.pObjAttached )
		return true;

	switch ( header.constraintType )
	{
		case ConstraintRagdoll: p.pSave->WriteAll(&params.ragdoll,&vphysics_save_constraintragdoll_t::m_DataMap); break;
		case ConstraintHinge: p.pSave->WriteAll(&params.hinge,&vphysics_save_constrainthinge_t::m_DataMap); break;
		case ConstraintFixed: p.pSave->WriteAll(&params.fixed,&vphysics_save_constraintfixed_t::m_DataMap); break;
		case ConstraintBallsocket: p.pSave->WriteAll(&params.ball,&vphysics_save_constraintballsocket_t::m_DataMap); break;
		case ConstraintSliding: p.pSave->WriteAll(&params.sliding,&vphysics_save_constraintsliding_t::m_DataMap); break;
		case ConstraintPulley: p.pSave->WriteAll(&params.pulley,&vphysics_save_constraintpulley_t::m_DataMap); break;
		case ConstraintLength: p.pSave->WriteAll(&params.length,&vphysics_save_constraintlength_t::m_DataMap); break;
		default: break;
	}

	return true;
}

template<class T>
static T ReadParams( IRestore* restore )
{
	T params{};
	restore->ReadAll(&params);
	return params;
}

static bool RestorePhysicsConstraint( const physrestoreparams_t& p )
{
	vphysics_save_cphysicsconstraint_t header = ReadParams<vphysics_save_cphysicsconstraint_t>(p.pRestore);
	CPhysicsEnvironment* env = static_cast<CPhysicsEnvironment*>(p.pEnvironment);
	IPhysicsObject* a = header.pObjReference;
	IPhysicsObject* b = header.pObjAttached;
	IPhysicsConstraintGroup* group = header.pGroup;
	if ( !header.constraintType || !a || !b )
	{
		*p.ppObject = new CPhysicsConstraint(env,nullptr,nullptr,ConstraintNone,nullptr,nullptr);
		return true;
	}

	IPhysicsConstraint* result = nullptr;
	switch ( header.constraintType )
	{
		case ConstraintRagdoll:
			result = env->CreateRagdollConstraint(a,b,group,ReadParams<vphysics_save_constraintragdoll_t>(p.pRestore));
			break;
		case ConstraintHinge:
			result = env->CreateHingeConstraint(a,b,group,ReadParams<vphysics_save_constrainthinge_t>(p.pRestore));
			break;
		case ConstraintFixed:
			result = env->CreateFixedConstraint(a,b,group,ReadParams<vphysics_save_constraintfixed_t>(p.pRestore));
			break;
		case ConstraintBallsocket:
			result = env->CreateBallsocketConstraint(a,b,group,ReadParams<vphysics_save_constraintballsocket_t>(p.pRestore));
			break;
		case ConstraintSliding:
			result = env->CreateSlidingConstraint(a,b,group,ReadParams<vphysics_save_constraintsliding_t>(p.pRestore));
			break;
		case ConstraintPulley:
			result = env->CreatePulleyConstraint(a,b,group,ReadParams<vphysics_save_constraintpulley_t>(p.pRestore));
			break;
		case ConstraintLength:
			result = env->CreateLengthConstraint(a,b,group,ReadParams<vphysics_save_constraintlength_t>(p.pRestore));
			break;
		default: break;
	}

	*p.ppObject = result;
	if ( result )
		result->SetGameData(p.pGameData);

	return true;
}

static bool SavePhysicsMotionController( const physsaveparams_t& p, CPhysicsMotionController* controller )
{
	vphysics_save_motioncontroller_t saved;
	controller->WriteToTemplate(saved);
	p.pSave->WriteAll(&saved);
	return true;
}

static bool RestorePhysicsMotionController( const physrestoreparams_t& p )
{
	vphysics_save_motioncontroller_t saved;
	p.pRestore->ReadAll(&saved);
	CPhysicsMotionController* controller = static_cast<CPhysicsMotionController*>(p.pEnvironment->CreateMotionController(nullptr));

	controller->InitFromTemplate(saved);
	*p.ppObject = controller;
	return true;
}

static bool SavePhysicsVehicleController( const physsaveparams_t& p, CPhysicsVehicleController* controller )
{
	vphysics_save_cvehiclecontroller_t saved{};
	controller->WriteToTemplate(saved);
	p.pSave->WriteAll(&saved);
	return true;
}

static bool RestorePhysicsVehicleController( const physrestoreparams_t& p )
{
	vphysics_save_cvehiclecontroller_t saved = ReadParams<vphysics_save_cvehiclecontroller_t>(p.pRestore);
	CPhysicsEnvironment* env = static_cast<CPhysicsEnvironment*>(p.pEnvironment);
	CPhysicsVehicleController* controller = new CPhysicsVehicleController(env,p.pGameTrace,saved);
	env->controllers.push_back(controller);
	*p.ppObject = controller;
	return true;
}

bool VRnSaveRestore::Save( const physsaveparams_t& p )
{
	if ( static_cast<unsigned>(p.type) >= PIID_NUM_TYPES )
		return false;

	WriteKey(p.pSave,p.pObject);
	switch ( p.type )
	{
		case PIID_IPHYSICSOBJECT: return SavePhysicsObject(p,static_cast<CPhysicsObject*>(p.pObject));
		case PIID_IPHYSICSSPRING: return SavePhysicsSpring(p,static_cast<CPhysicsSpring*>(p.pObject));
		case PIID_IPHYSICSCONSTRAINTGROUP: return SavePhysicsConstraintGroup(p,static_cast<CPhysicsConstraintGroup*>(p.pObject));
		case PIID_IPHYSICSCONSTRAINT: return SavePhysicsConstraint(p,static_cast<CPhysicsConstraint*>(p.pObject));
		case PIID_IPHYSICSSHADOWCONTROLLER: return SavePhysicsShadowController(p,static_cast<IPhysicsShadowController*>(p.pObject));
		case PIID_IPHYSICSMOTIONCONTROLLER: return SavePhysicsMotionController(p,static_cast<CPhysicsMotionController*>(p.pObject));
		case PIID_IPHYSICSVEHICLECONTROLLER: return SavePhysicsVehicleController(p,static_cast<CPhysicsVehicleController*>(p.pObject));
		case PIID_UNKNOWN:
			AssertMsg(false,"Physics cannot save the specified type");
			return false;
		case PIID_IPHYSICSFLUIDCONTROLLER:
		case PIID_IPHYSICSPLAYERCONTROLLER:
		default: return false;
	}
}

bool VRnSaveRestore::Restore( const physrestoreparams_t& p )
{
	if ( static_cast<unsigned>(p.type) >= PIID_NUM_TYPES )
		return false;

	unsigned long long key = ReadKey(p.pRestore);
	*p.ppObject = nullptr;
	bool ok;
	switch ( p.type )
	{
		case PIID_IPHYSICSOBJECT: ok = RestorePhysicsObject(p); break;
		case PIID_IPHYSICSSPRING: ok = RestorePhysicsSpring(p); break;
		case PIID_IPHYSICSCONSTRAINTGROUP: ok = RestorePhysicsConstraintGroup(p); break;
		case PIID_IPHYSICSCONSTRAINT: ok = RestorePhysicsConstraint(p); break;
		case PIID_IPHYSICSMOTIONCONTROLLER: ok = RestorePhysicsMotionController(p); break;
		case PIID_IPHYSICSVEHICLECONTROLLER: ok = RestorePhysicsVehicleController(p); break;
		case PIID_UNKNOWN:
		case PIID_IPHYSICSFLUIDCONTROLLER:
		case PIID_IPHYSICSSHADOWCONTROLLER:
		case PIID_IPHYSICSPLAYERCONTROLLER:
		default: return false;
	}

	if ( ok && key && *p.ppObject )
		s_KeyToPtr[key] = *p.ppObject;

	return ok;
}
