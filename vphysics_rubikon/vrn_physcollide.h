//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#pragma once
#include "rubikon/rnmath.h"
#include <vector>

class RnHull;
class RnBVH;
class VRnShapeMaterials
{
public:
	VRnShapeMaterials( std::vector<unsigned char, std::allocator<unsigned char> > arg0 );

	int GetMaterial( int arg0 ) const;

	std::vector<unsigned char> indices;
};
class CPhysCollide
{
public:
	CPhysCollide();
	CPhysCollide( const CPhysCollide& ) = delete;
	CPhysCollide( std::vector<RnHull*, std::allocator<RnHull*> > arg0, float arg1, RnVector3 const& arg2 );
	CPhysCollide( std::vector<RnBVH*, std::allocator<RnBVH*> > arg0, float arg1, RnVector3 const& arg2 );
	~CPhysCollide();

	CPhysCollide& operator=( const CPhysCollide& ) = delete;

	void SetHullMaterials( std::vector<VRnShapeMaterials, std::allocator<VRnShapeMaterials> > arg0 );
	void SetBVHMaterials( std::vector<VRnShapeMaterials, std::allocator<VRnShapeMaterials> > arg0 );
	const VRnShapeMaterials* GetHullMaterials( unsigned long arg0 ) const;
	const VRnShapeMaterials* GetBVHMaterials( unsigned long arg0 ) const;
	void OutputDebugInfo() const;
	RnBounds3 ComputeLocalBounds() const;
	void ComputeOrthographicAreas( float arg0 );
	float ComputeOrthographicArea( RnVector3 const& arg0 ) const;

	std::vector<RnHull*> hulls;
	std::vector<RnBVH*> meshes;
	std::vector<VRnShapeMaterials> hullMaterials, meshMaterials;
	float volume = 0;
	RnVector3 center{}, inertia{}, areas{1,1,1};
	int index = 0;
};
RnHull* InflateHull( const RnHull*, float );
class RnContact;
struct RnManifold;
int GetContactSurfaceProp( const RnContact&, const RnManifold&, bool second );
