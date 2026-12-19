//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#pragma once
#include "array.h"
#include "graphedge.h"
#include "dynamictree.h"
class RnWheelJoint;

class RnBody;
struct RnVector3;
class RnVehicleDesc;

class RnVehicleBodies
{
public:
	RnVehicleBodies( RnVehicleDesc const& config );
	~RnVehicleBodies();
	RnVehicleBodies( const RnVehicleBodies& ) = delete;
	RnVehicleBodies& operator=( const RnVehicleBodies& ) = delete;

	struct Wheel
	{
		RnBody* body;
		RnWheelJoint* joint;
		RnArray<RnVector3> vertices;
		RnQuaternion localPlane{ 0,0,0,1 };
		float radius, halfThickness;
	};

	using CastResult = RnRayCastCallback;

	RnBody* GetChassisBody() const;
	RnBody* GetWheelBody( int i ) const;
	RnWheelJoint* GetWheelJoint( int i ) const;
	int FindWheelBody( RnBody const* body ) const;
	int GetWheelCount() const;
	RnVector3 GetLocalChassisForward() const;
	RnVector3 GetLocalChassisLeft() const;
	RnVector3 GetLocalChassisUp() const;
	RnVector3 GetChassisForward() const;
	RnVector3 GetChassisLeft() const;
	RnVector3 GetChassisUp() const;
	float GetChassisPitch() const;
	float GetChassisYaw() const;
	float GetChassisRoll() const;
	float GetChassisWeight() const;
	RnVector3 GetWheelCenter( int i ) const;
	RnQuaternion GetWheelPlaneOrientation( int i ) const;
	RnVector3 GetWheelForward( int i ) const;
	RnVector3 GetWheelLeft( int i ) const;
	RnVector3 GetWheelUp( int i ) const;
	float GetWheelRadius( int i ) const;
	float GetWheelHalfThickness( int i ) const;
	float GetWheelSpinAngle( int i ) const;
	float GetWheelSpinAngularVelocity( int i ) const;
	const RnVector3* GetWheelGJKHullVertices( int i ) const;
	int GetWheelGJKHullVertexCount( int i ) const;
	float GetForwardSpeed() const;
	float GetGroundSpeed() const;
	float GetVerticalSpeed() const;
	RnVector3 GetVelocity() const;
	RnVector3 GetAngularVelocity() const;
	void RefreshWheelContacts();
	void BuildGJKHullVerts( float radius, float halfThickness, RnArray<RnVector3>& vertices );
	RnVehicleBodies::CastResult CastWheel( int i, RnVector3 const& startPosition, RnVector3 const& displacement ) const;

	RnBody* chassis = nullptr;
	RnArray<Wheel> wheels;
	int axes = 0;
	float totalMass = 0;
};

float rnComputeHalfExtent( RnBody const* body, RnVector3 const& direction );
