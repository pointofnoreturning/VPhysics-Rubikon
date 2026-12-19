//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#pragma once

#include "graphedge.h"
#include <cstddef>

enum class RnJointType : int
{
	Spherical = 0, Revolute = 1, Prismatic = 2, Rigid = 3,
	Distance = 4, Pulley = 5, Vehicle = 6, Wheel = 7
};

struct RnLimit
{
	float lower, upper;
};

struct RnLinearConstraint1
{
	RnVector3 rA, rB, axis;
	float mass, lambda;
	float invMassA, invMassB;
	RnVector3 angularA, angularB;
};

struct RnLinearLimitConstraint
{
	RnVector3 rA, rB, axis;
	float bias, mass, lambda, lower, upper;
	float invMassA, invMassB;
	RnVector3 angularA, angularB;
};

struct RnSoftLinearConstraint1
{
	RnVector3 rA, rB, axis;
	float bias, gamma, mass, lambda, maxLambda;
	float invMassA, invMassB;
	RnVector3 angularA, angularB;
};

struct RnLinearConstraint3
{
	RnVector3 rA, rB;
	RnMat3 mass;
	RnVector3 lambda;
	float invMassA, invMassB;
	RnMat3 invInertiaA, invInertiaB;
};

struct RnSoftLinearConstraint3
{
	RnVector3 rA, rB, bias, gamma;
	RnMat3 mass;
	RnVector3 lambda;
	float maxLambda, invMassA, invMassB;
	RnMat3 invInertiaA, invInertiaB;
};

struct RnAngularConstraint1
{
	RnVector3 axis;
	float mass, lambda;
	RnVector3 angularA, angularB;
};

struct RnSoftAngularConstraint1
{
	RnVector3 axis;
	float bias, gamma, mass, lambda, maxLambda;
	RnVector3 angularA, angularB;
};

class RnJoint : public RnListNode<RnJoint>
{
public:
	RnJoint( RnWorld* owner, RnJointType kind, RnBody* a, RnTransform const& frameA, RnBody* b, RnTransform const& frameB, bool collide );
	~RnJoint() override;

	virtual bool ShouldDisableContinuousCollisionDetection() const;
	virtual float GetConstraintForce( float dt ) const = 0;
	virtual float GetConstraintTorque( float dt ) const = 0;
	virtual int LoadVelocityConstraints( unsigned char* buffer, RnVector3* velocities, int indexA, int indexB, float dt ) = 0;

	virtual int SolveVelocityConstraints( unsigned char* buffer, RnVector3* velocities ) = 0;
	virtual int SaveVelocityConstraints( unsigned char* buffer ) = 0;
	virtual bool ProjectPositionConstraints() = 0;
	virtual bool IsBlockSolved() const;
	virtual void ResetLambdas();

	void EnableLinearConstraints();
	void DisableLinearConstraints();
	RnVector3 GetOrigin1() const;
	RnQuaternion GetBasis1() const;
	RnTransform GetFrame1() const;
	RnVector3 GetOrigin2() const;
	RnQuaternion GetBasis2() const;
	RnTransform GetFrame2() const;
	static int GetMaxConstraintSize();

	RnWorld* world;
	RnJointType type;
	RnBody* bodies[2];
	RnTransform frames[2];
	bool collideConnected;
	bool enabled = true;
	bool linearEnabled = true;
	RnJointEdge edges[2];
	unsigned long long islandStamp = 0;
	void* userData = nullptr;    // adapter constraint back-pointer
};

void rnCreateConstraint( RnSoftLinearConstraint1& c, const RnBody* a, const RnVector3& rA, const RnBody* b, const RnVector3& rB,
	const RnVector3& axis, float bias, float gamma, float lambda, float maxLambda );
void rnCreateConstraint( RnSoftLinearConstraint3& c, const RnBody* a, const RnVector3& rA, const RnBody* b, const RnVector3& rB,
	const RnVector3& bias, const RnVector3& gamma, const RnVector3& lambda, float maxLambda );
void rnCreateConstraint( RnLinearLimitConstraint& c, const RnBody* a, const RnVector3& rA, const RnBody* b, const RnVector3& rB,
	float bias, const RnVector3& axis, float lambda, float lower, float upper );
void rnSolveConstraint( RnLinearLimitConstraint& c, RnVector3& vA, RnVector3& wA, RnVector3& vB, RnVector3& wB );
void rnCreateConstraint( RnLinearConstraint1& c, const RnBody* a, const RnVector3& rA, const RnBody* b, const RnVector3& rB,
	const RnVector3& axis, float lambda );
void rnSolveConstraint( RnSoftLinearConstraint1& c, RnVector3& vA, RnVector3& wA, RnVector3& vB, RnVector3& wB );
void rnCreateConstraint( RnLinearConstraint3& c, const RnBody* a, const RnVector3& rA, const RnBody* b, const RnVector3& rB,
	const RnVector3& lambda );
void rnCreateConstraint( RnAngularConstraint1& c, const RnBody* a, const RnBody* b, const RnVector3& axis, float lambda );
void rnCreateConstraint( RnSoftAngularConstraint1& c, const RnBody* a, const RnBody* b, const RnVector3& axis,
	float bias, float gamma, float lambda, float maxLambda );
