//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#pragma once

#include "graphedge.h"
#include "mass.h"
#include "rncommon.h"
#include <cfloat>

class RnMeshShape;
class RnSphereShape;
class RnCapsuleShape;
class RnHullShape;
class RnBVH;
class RnHull;
struct RnSphere;
struct RnCapsule;
struct RnMaterial;
struct RnFilter;
struct RnMassProperties;
struct RnPlane3;

enum class RnBodyType : int { Static = 0, Kinematic = 1, Dynamic = 2 };

class RnBody : public RnListNode<RnBody>
{
public:
	RnBody( RnWorld* owner );
	~RnBody() override;
	RnBody( const RnBody& ) = delete;
	RnBody& operator=( const RnBody& ) = delete;

	void SleepUnchecked();
	void WakeUp();
	void WakeTouchingBodies();
	void Sleep();
	RnMeshShape* AddMesh( RnBVH* value, const RnMaterial& material, const RnFilter& filter );
	float GetVolume() const;
	RnMassProperties GetLocalMassProperties() const;
	void SetLocalMassProperties( const RnMassProperties& value );
	void RebuildMass();
	void SetType( RnBodyType value, bool wake );
	void SetLocalMassCenterOffset( RnVector3 const& offset );
	RnSphereShape* AddSphere( const RnSphere& value, const RnMaterial& material, const RnFilter& filter, bool rebuild );

	RnCapsuleShape* AddCapsule( const RnCapsule& value, const RnMaterial& material, const RnFilter& filter, bool rebuild );

	RnHullShape* AddHull( RnHull* value, const RnMaterial& material, const RnFilter& filter, bool rebuild );
	void RemoveShape( RnShape* shape, bool rebuild );
	void SetGravityScale( float scale, bool wake );
	float GetGravityScale() const;
	RnPlane3 TransformPlaneToLocal( const RnPlane3& plane ) const;
	RnPlane3 TransformPlaneToWorld( const RnPlane3& plane ) const;
	void SetVelocityFromKeyframe( const RnTransform& target, float dt );
	void AddJoint( RnJointEdge* edge );
	void RemoveJoint( RnJointEdge* edge );
	void AddContact( RnContactEdge* edge );
	void RemoveContact( RnContactEdge* edge );
	bool IsTouching() const;
	void ResetSweep();
	RnVector3 IntegrateForces( RnVector3 const& gravity, float dt ) const;
	RnVector3 IntegrateTorques( float dt ) const;
	void IntegrateVelocities( RnVector3 const& linear, RnVector3 const& angular, float dt );
	void ApplyLinearPush( const RnVector3& push );
	void ApplyLinearPushAt( const RnVector3& push, const RnVector3& offset );
	void ApplyAngularPush( const RnVector3& push );
	bool IsTOIPartner( RnContactEdge const* edge ) const;
	bool HasJointPreventingContinuousCollision() const;
	bool HasLinearJointToDynamicBody() const;
	bool AdvanceToTOI( float fraction );
	void IntegrateVelocitiesTOI( float dt );
	void SolveTOI( float dt, bool allowProjection );
	void Backup();
	void MoveProxies();
	void SetPosition( const RnVector3& value, bool wake );
	void Translate( const RnVector3& value, bool wake );
	void SetOrientation( const RnQuaternion& value, bool wake );
	void Rotate( const RnQuaternion& value, bool wake );
	void SetTransform( const RnTransform& value, bool wake );

	void AdjustWheelSpeculativeTransform( RnTransform& pose );

	RnWorld* world;
	RnBodyType type = RnBodyType::Static;
	bool allowSleep = true;
	bool asleep = true;
	float sleepTime = 0;
	bool allowTOI = true;
	bool isVehicleWheel = false;           // rnFindVehicle
	int shapeCount = 0;
	RnListNode<RnShape> shapes;
	float inverseMass = 0;
	RnMat3 localInertia = {};               // local inverse inertia
	RnMat3 inverseInertia = {};             // world space
	RnVector3 localMassCenter = {};
	RnVector3 localMassCenterOffset = {};
	RnVector3 worldMassCenter = {};
	float gravityScale = 1;
	RnTransform transform = { {}, { 0, 0, 0, 1 } };
	RnVector3 linearVelocity = {};
	RnVector3 angularVelocity = {};
	float linearDamping = 0;
	float angularDamping = 0;
	RnVector3 force = {};
	RnVector3 torque = {};
	int jointCount = 0;
	RnJointEdge* joints = nullptr;
	int contactCount = 0;
	RnContactEdge* contacts = nullptr;
	unsigned long long islandStamp = 0;
	int islandIndex = -1;
	int activeIndex = -1;
	float sweepFraction = 0;
	RnVector3 sweepCenter = {};
	RnQuaternion sweepOrientation = { 0, 0, 0, 1 };
	float minMotionRadius = FLT_MAX;
	float maxMotionRadius = 0;
	bool queuedForTOI = false;
	void* userData = nullptr;               // VRnPhysicsObject in the adapter
};
