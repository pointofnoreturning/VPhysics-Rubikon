//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#pragma once

#include "graphedge.h"
#include "array.h"
#include "param_types.h"

struct RnSweep;
struct RnTOIQuery;
enum class RnContactType : int { Convex, Mesh, Wheel };

struct RnContactConstraint
{
	int indexA, indexB;
	float friction;
	RnVector3 normal;
	float twistMass, twistImpulse, twistLimit;
	RnVector3 twistA, twistB;
	RnVector3 tangents[2], offsetA, offsetB;
	float tangentMass[2][2], tangentImpulses[2], tangentLimit;
	float invMassA, invMassB;
	RnVector3 tangentA[2], tangentB[2];
	int pointCount;
	struct Point
	{
		RnVector3 normal, offsetA, offsetB;
		float bias, softness, mass, impulse, invMassA, invMassB;
		RnVector3 angularA, angularB;
	} points[4];
	float twistRadius[4];
	unsigned char padding[12];
};

class RnContact : public RnListNode<RnContact>
{
public:
	RnContact( RnWorld* owner, RnContactType kind, RnShape* a, RnShape* b );
	~RnContact() override;

	virtual void Collide() = 0;
	virtual int LoadVelocityConstraints( unsigned char* buffer, RnVector3* velocities, int indexA, int indexB, float dt, bool warm );

	virtual int SolveVelocityConstraints( unsigned char* buffer, RnVector3* velocities );
	virtual int SaveVelocityConstraints( unsigned char* buffer );
	virtual bool ProjectPositionConstraints( float factor );
	virtual float ComputeTOI( RnSweep const& a, RnSweep const& b, float maxTime ) = 0;
	void SetTOIPose( RnBody const* body, RnTransform const& pose );
	void ClearTOIPose();
	RnTransform GetBodyTransform( RnBody const* body ) const;
	RnVector3 GetBodyMassCenter( RnBody const* body ) const;
	bool IsTouching() const;
	static int GetMaxConstraintSize();
	float ComputeSafeTOI( RnTOIQuery const& query, RnSweep const& a, RnSweep const& b ) const;

	RnWorld* world;
	RnContactType type;
	RnShape* shapes[2];
	RnBody* bodies[2];
	RnContactEdge edges[2];
	unsigned long long islandStamp = 0;
	int activeIndex = -1;
	int touchFlags = 0;             // SolveTOI accumulates prior (2) and current (4) contact.
	RnArray<RnManifold> manifolds;
	RnBody const* toiBody = nullptr;
	RnTransform toiPose = { {}, { 0, 0, 0, 1 } };
};
