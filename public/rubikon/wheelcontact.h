//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#pragma once

#include "convexcontact.h"
#include "array.h"

class RnBVH;
class RnVehicle;

class RnWheelManifoldExtraData
{
public:
	enum Feature : unsigned char { Unknown, Face, Edge, Vertex };

	void SetHullFeature( const RnHull& shape, const RnTransform& pose, const RnVector3& worldPoint );
	void AddHullFace( int face );

	RnVector3 originalNormal;
	float dragImpulses[2];
	Feature feature;
	RnVector3 point, edgeDirection;
	RnVector3 triangle[3];
	const RnHull* hull;
	RnTransform transform;
	unsigned char faces[4], faceCount;
	bool culled;
};

struct RnWheelContactConstraint
{
	int indexA, indexB, wheel, other, wheelIndex, pointCount;
	RnVector3 tangents[2], wheelArm, otherArm, wheelAngular[2], otherAngular[2], axle;
	float radius, wheelInvMass, otherInvMass, mass[2], blend;
	float staticFriction[2], rollingFriction[2], friction[4], drag[4];
	float impulses[2], dragImpulses[2], slip[3];
	RnContactConstraint::Point points[4];
	unsigned char padding[8];
};

class RnWheelContact : public RnContact
{
public:
	RnWheelContact( RnWorld* owner, RnShape* a, RnShape* b );
	~RnWheelContact() override;

	struct RnWheelManifold
	{
		bool IsOrderedBefore( const RnWheelManifold& other ) const;

		RnWheelContact* contact;
		int index;
	};

	void Collide() override;
	float ComputeTOI( const RnSweep&, const RnSweep&, float ) override;
	int SolveVelocityConstraints( unsigned char* buffer, RnVector3* velocities ) override;
	int SaveVelocityConstraints( unsigned char* buffer ) override;
	bool ProjectPositionConstraints( float factor ) override;
	int LoadVelocityConstraints( unsigned char* buffer, RnVector3* velocities, int ia, int ib, float dt, bool warm ) override;

	bool IsWheelShape1() const;
	RnVehicle* GetVehicle() const;
	int GetWheelIndex() const;
	void ModifyContactPlane( const RnTransform& other, const RnVector3& left, RnManifold& m );
	void AddConvexManifold( const RnTransform& wheel, const RnTransform& other, const RnShape* shape,
	                        const RnVector3& left, const RnGJKQuery& query );
	void CollideWheelConvex( RnShape* wheel, RnShape* other, const RnTransform& a, const RnTransform& b );
	void ModifyLeverArms( const RnVector3& normal, RnVector3& ra, RnVector3& rb ) const;
	void ClassifyTriangleFeature( const RnBVH&, const RnVector3& scale, const RnTransform&, const RnManifold&, RnWheelManifoldExtraData& ) const;

	void CollideWheelMesh( const RnTransform& a, const RnTransform& b );
	float ComputeOriginalManifoldSeparation( int index ) const;
	bool IsManifoldCulled( int index ) const;
	static void CullSeamManifold( const RnWheelManifold& from, const RnWheelManifold& to );
	static void CullSeamManifolds( RnBody& wheel );

	RnVehicle* vehicle;
	int wheelIndex;
	bool wheelShape1;
	RnArray<RnWheelManifoldExtraData> extra;
	RnContactCache cache{};
};

void ProjectDragImpulses( const RnManifold&, const RnManifold&, RnWheelManifoldExtraData& );
RnVector3 CalcWheelSupport( const RnVector3& center, const RnVector3& direction, const RnVector3& x,
                            const RnVector3& z, float radius, float halfThickness );
bool IsFeatureOnFace( const RnWheelManifoldExtraData&, const RnVector3*, int count, const RnVector3& normal );
bool IsFeatureOnVoidedFaces( const RnWheelManifoldExtraData&, const RnWheelManifoldExtraData& );
void ClassifyHullFeatureFromSATCache( const RnContactCache&, const RnHull&, const RnTransform&, const RnManifold&, RnWheelManifoldExtraData& );
