//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#pragma once

#include "gjk.h"

class RnHull;

struct RnSweep
{
	RnTransform At( float time ) const;

	float fraction = 0; // At() uses the supplied time directly.
	RnVector3 localCenter{}, startCenter{}, endCenter{};
	RnQuaternion startRotation{ 0, 0, 0, 1 }, endRotation{ 0, 0, 0, 1 };
};

struct RnTOIQuery
{
	enum State { Overlapped = 2, Touching, Separated, Failed } state;
	float time;
	RnVector3 pointA, pointB;
};

class RnTOIProxy : public RnGJKProxy
{
public:
	RnTOIProxy( int n, const RnVector3* points, float r, RnHull* shape );
	float GetRadius() const;
	RnHull* GetHull() const;

private:
	float radius;
	RnHull* hull;
};

class RnSeparationFunction
{
public:
	RnSeparationFunction();
	RnSeparationFunction( const RnSweep&, const RnTOIProxy*, const RnSweep&, const RnTOIProxy*,
	                      const RnGJKQuery&, RnGJKSimplexCache, float time );

	enum Type { Unknown, Fixed, Edges, FaceA, FaceB };

	Type GetType() const;
	float FindMinSeparation( int& indexA, int& indexB, float time ) const;
	float Evaluate( int indexA, int indexB, float time ) const;
	void ForceFixedAxis( float time );
	void ForceFixedAxis( const RnVector3& direction );
	Type ComputeType( const RnSweep&, const RnTOIProxy*, const RnSweep&, const RnTOIProxy*,
	                  const RnGJKQuery&, RnGJKSimplexCache, float time ) const;

private:
	float Separation( int& i, int& j, float time, bool findSupport ) const;

	Type type = Unknown;
	RnSweep sweepA;
	const RnTOIProxy* proxyA = nullptr;
	RnSweep sweepB;
	const RnTOIProxy* proxyB = nullptr;
	// World normal, two local edges, or a local face normal and point.
	RnVector3 axis{}, point{};
};

RnTOIQuery rnTOI( const RnSweep&, const RnTOIProxy&, const RnSweep&, const RnTOIProxy&,
                  float maxTime, int maxIterations );
RnTOIQuery rnTOI( const RnTransform&, const RnVector3& endA, const RnTOIProxy&,
                  const RnTransform&, const RnVector3& endB, const RnTOIProxy&,
                  float maxTime, int maxIterations );
