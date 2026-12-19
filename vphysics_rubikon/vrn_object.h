//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#pragma once

#include "tier1/strtools.h"
#include "vphysics_interface.h"
#include "tier1/utlvector.h"
#include "rubikon/body.h"
#include "rubikon/shape.h"
#include <string>
#include <vector>

class RnWorld;
class RnHull;
class CPhysicsEnvironment;
class IVRnObjectDestroyedListener;
class vphysics_save_cphysicsobject_t;

class CPhysicsObject final : public IPhysicsObject
{
public:
	CPhysicsObject( const CPhysicsObject& ) = delete;
	CPhysicsObject( RnBody*, CPhysCollide*, CPhysicsEnvironment*, bool, int, const objectparams_t* );
	~CPhysicsObject() override;

	CPhysicsObject& operator=( const CPhysicsObject& ) = delete;

	bool			IsStatic() const override;
	bool			IsAsleep() const override;
	bool			IsTrigger() const override;
	bool			IsFluid() const override;
	bool			IsHinged() const override;
	bool			IsCollisionEnabled() const override;
	bool			IsGravityEnabled() const override;
	bool			IsDragEnabled() const override;
	bool			IsMotionEnabled() const override;
	bool			IsMoveable() const override;
	bool			IsAttachedToConstraint( bool bExternalOnly ) const override;

	void			EnableCollisions( bool enable ) override;
	void			EnableGravity( bool enable ) override;
	void			EnableDrag( bool enable ) override;
	void			EnableMotion( bool enable ) override;

	void			SetGameData( void* pGameData ) override;
	void*			GetGameData() const override;
	void			SetGameFlags( unsigned short userFlags ) override;
	unsigned short	GetGameFlags() const override;
	void			SetGameIndex( unsigned short gameIndex ) override;
	unsigned short	GetGameIndex() const override;

	void			SetCallbackFlags( unsigned short callbackflags ) override;
	unsigned short	GetCallbackFlags() const override;

	void			Wake() override;
	void			Sleep() override;
	void			RecheckCollisionFilter() override;
	void			RecheckContactPoints() override;

	void			SetMass( float mass ) override;
	float			GetMass() const override;
	float			GetInvMass() const override;
	Vector			GetInertia() const override;
	Vector			GetInvInertia() const override;
	void			SetInertia( const Vector& inertia ) override;

	void			SetDamping( const float* speed, const float* rot ) override;
	void			GetDamping( float* speed, float* rot ) const override;

	void			SetDragCoefficient( float* pDrag, float* pAngularDrag ) override;
	void			SetBuoyancyRatio( float ratio ) override;

	int				GetMaterialIndex() const override;
	void			SetMaterialIndex( int materialIndex ) override;

	unsigned int	GetContents() const override;
	void			SetContents( unsigned int contents ) override;

	float			GetSphereRadius() const override;
	float			GetEnergy() const override;
	Vector			GetMassCenterLocalSpace() const override;

	void			SetPosition( const Vector& worldPosition, const QAngle& angles, bool isTeleport ) override;
	void			SetPositionMatrix( const matrix3x4_t& matrix, bool isTeleport ) override;

	void			GetPosition( Vector* worldPosition, QAngle* angles ) const override;
	void			GetPositionMatrix( matrix3x4_t* positionMatrix ) const override;

	void			SetVelocity( const Vector* velocity, const AngularImpulse* angularVelocity ) override;
	void			SetVelocityInstantaneous( const Vector* velocity, const AngularImpulse* angularVelocity ) override;
	void			GetVelocity( Vector* velocity, AngularImpulse* angularVelocity ) const override;
	void			AddVelocity( const Vector* velocity, const AngularImpulse* angularVelocity ) override;
	void			GetVelocityAtPoint( const Vector& worldPosition, Vector* pVelocity ) const override;
	void			GetImplicitVelocity( Vector* velocity, AngularImpulse* angularVelocity ) const override;

	void			LocalToWorld( Vector* worldPosition, const Vector& localPosition ) const override;
	void			WorldToLocal( Vector* localPosition, const Vector& worldPosition ) const override;
	void			LocalToWorldVector( Vector* worldVector, const Vector& localVector ) const override;
	void			WorldToLocalVector( Vector* localVector, const Vector& worldVector ) const override;

	void			ApplyForceCenter( const Vector& forceVector ) override;
	void			ApplyForceOffset( const Vector& forceVector, const Vector& worldPosition ) override;
	void			ApplyTorqueCenter( const AngularImpulse& torque ) override;

	void			CalculateForceOffset( const Vector& forceVector, const Vector& worldPosition, Vector* centerForce, AngularImpulse* centerTorque ) const override;
	void			CalculateVelocityOffset( const Vector& forceVector, const Vector& worldPosition, Vector* centerVelocity, AngularImpulse* centerAngularVelocity ) const override;
	float			CalculateLinearDrag( const Vector& unitDirection ) const override;
	float			CalculateAngularDrag( const Vector& objectSpaceRotationAxis ) const override;

	bool			GetContactPoint( Vector* contactPoint, IPhysicsObject** contactObject ) const override;

	void			SetShadow( float maxSpeed, float maxAngularSpeed, bool allowPhysicsMovement, bool allowPhysicsRotation ) override;
	void			UpdateShadow( const Vector& targetPosition, const QAngle& targetAngles, bool tempDisableGravity, float timeOffset ) override;

	int				GetShadowPosition( Vector* position, QAngle* angles ) const override;
	IPhysicsShadowController*	GetShadowController() const override;
	void			RemoveShadowController() override;
	float			ComputeShadowControl( const hlshadowcontrol_params_t& params, float secondsToArrival, float dt ) override;

	const CPhysCollide*	GetCollide() const override;
	const char*		GetName() const override;

	void			BecomeTrigger() override;
	void			RemoveTrigger() override;

	void			BecomeHinged( int localAxis ) override;
	void			RemoveHinged() override;

	IPhysicsFrictionSnapshot*	CreateFrictionSnapshot() override;
	void			DestroyFrictionSnapshot( IPhysicsFrictionSnapshot* pSnapshot ) override;

	void			OutputDebugInfo() const override;

	float			GetBuoyancyRatio() const override;

	void SetSphereRadius( float );
	void SaveInterpolationPose( unsigned tick );
	void SaveInterpolationEndPose();
	void GetInterpolatedPose( RnVector3*, RnQuaternion* ) const;
	void SetUseAlternateGravity( bool );
	unsigned GetCollisionHints() const;
	void* GetPredictedInterface() const;
	void UpdateEnvironment( CPhysicsEnvironment* );
	void RemoveDestroyedListener( IVRnObjectDestroyedListener* );
	void AddDestroyedListener( IVRnObjectDestroyedListener* );
	void ClampVelocity();
	void AddToPosition( RnVector3 );
	void SetPosition( const Vector& );
	RnVector3 GetPosition();
	RnVector3 GetVelocity();
	void CalculateBuoyancy();
	float GetMaterialDensity() const;
	bool IsControlledByGame() const;
	bool IsSphere() const;
	float GetLinearDragInDirection( const RnVector3& ) const;
	float GetAngularDragInDirection( const RnVector3& ) const;
	void PostSimulation( float dt );
	void CalculateLocalInertia();
	void SetShadowController( IPhysicsShadowController* );
	void WriteToTemplate( vphysics_save_cphysicsobject_t& );
	void RecheckContactPoints( bool touch );
	void RecomputeDragBases();
	void UpdateMassProperties();
	void SetMassCenterOverride( const Vector& );
	void SetInertiaInMetres( RnVector3 );
	void UpdateLayer();
	void SetCollisionHints( unsigned );
	void SyncWith( IPhysicsObject* );
	void UpdateMaterialProperties();
	void SetHullInflation( float );
	void ReadFromTemplate( vphysics_save_cphysicsobject_t& );

	// The world owns the body until the adapter removes it.
	void* gameData;
	std::string name;
	CPhysCollide* collide;
	unsigned short gameFlags = 0, gameIndex = 0, callbacks = 0x1127;
	unsigned hints = 0;
	bool fixed, motionDisabled = false;
	int material;
	unsigned contents = 1;
	float mass, invMass;
	RnVector3 center{};
	bool overrideCenter = false, collisions, dragEnabled = false;
	float drag = 0, angularDrag = 0;
	RnVector3 dragBasis{}, angularBasis{};
	float density = 1, buoyancy = 0, volume;
	bool trigger = false, kinematic = false;
	unsigned short surfaceMaterial = 0;
	int hingeAxis = 0;
	bool hinged = false;
	unsigned char unknown09d[3]{};
	bool hingeApplied = false;
	RnVector3 implicitLinear{}, implicitAngular{};
	RnTransform previous{}, startPose{}, endPose{};
	unsigned startTick = 0, endTick = 0;
	RnVector3 lastLinear{}, lastAngular{}, savedLinear{}, savedAngular{};
	bool useSavedVelocity = false;
	float inertiaLimit;
	RnVector3 unitInertia{}, inertia{}, inverseInertia{};
	CUtlVector<IVRnObjectDestroyedListener*> listeners;
	IPhysicsShadowController* shadow = nullptr;
	IPhysicsFluidController* fluid = nullptr;
	bool gravityDisabled = false;
	RnBody* body;
	CPhysicsEnvironment* environment;
	RnWorld* world;
	float inflation = 0;
	std::vector<RnHull*> inflatedHulls;
};

inline CPhysicsObject* ObjectFromBody( const RnBody* body )
{
	return body ? static_cast<CPhysicsObject*>( body->userData ) : nullptr;
}

void StoreVelocity( RnBody* body, RnVector3& field, RnVector3 value );

template<class F> void ForShapes( RnBody* body, F visit )
{
	RnListNode<RnShape>& list = body->shapes;

	for ( RnListNode<RnShape>* node = list.next; node != &list; node = node->next )
		visit( static_cast<RnShape*>( node ) );
}

class IVRnListenerAttachment
{
public:
	virtual ~IVRnListenerAttachment() = default;
	virtual void OnVRnObjectAttached( CPhysicsObject* );
	virtual void OnVRnObjectDetached( CPhysicsObject*, bool destroyed );
};

class IVRnObjectDestroyedListener
{
public:
	virtual ~IVRnObjectDestroyedListener() = default;
	virtual void OnVRnObjectDestroyed( CPhysicsObject* ) = 0;
};

class CVRnTrackedObject : public IVRnObjectDestroyedListener
{
public:
	~CVRnTrackedObject() override;

	void OnVRnObjectDestroyed( CPhysicsObject* ) override;
	void SetObject( CPhysicsObject* );

	CPhysicsObject* object = nullptr;
	IVRnListenerAttachment* attachment = nullptr;
};

class CVRnTrackedObjectList : public IVRnObjectDestroyedListener
{
public:
	~CVRnTrackedObjectList() override;

	void OnVRnObjectDestroyed( CPhysicsObject* ) override;
	void Clear();

	std::vector<CPhysicsObject*> objects;
	IVRnListenerAttachment* attachment = nullptr;
};
