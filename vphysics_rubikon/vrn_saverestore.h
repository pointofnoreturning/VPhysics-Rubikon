//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#pragma once

#include "vrn_object_save.h"
#include "vrn_shadow_controller.h"
#include "vrn_spring.h"
#include "vrn_constraint.h"
#include "vrn_constraint_group.h"
#include "vrn_motion_controller.h"
#include "vrn_vehicle_controller.h"
#include "isaverestore.h"

class CVPhysPtrSaveRestoreOps : public CDefSaveRestoreOps
{
public:
	void Save( const SaveRestoreFieldInfo_t&, ISave* ) override;
	void Restore( const SaveRestoreFieldInfo_t&, IRestore* ) override;
	void PreSave();
	void PostSave();
	void PreRestore();
	void PostRestore();
};

class CVPhysPtrUtlVectorSaveRestoreOps final : public CVPhysPtrSaveRestoreOps
{
public:
	void Save( const SaveRestoreFieldInfo_t&, ISave* ) override;
	void Restore( const SaveRestoreFieldInfo_t&, IRestore* ) override;
};

class VRnSaveRestore
{
public:
	bool Save( const physsaveparams_t& );
	void PreSave();
	void PostSave();
	bool Restore( const physrestoreparams_t& );
	void PreRestore( const physprerestoreparams_t& );
	void PostRestore();

	static VRnSaveRestore s_SaveRestore;
};

struct vphysics_save_shadowcontrolparams_t : hlshadowcontrol_params_t
{
	DECLARE_SIMPLE_DATADESC();
};

struct vphysics_save_constraintbreakable_t : constraint_breakableparams_t
{
	DECLARE_SIMPLE_DATADESC();
};

struct vphysics_save_constraintaxislimit_t : constraint_axislimit_t
{
	DECLARE_SIMPLE_DATADESC();
};

struct vphysics_save_constraintfixed_t : constraint_fixedparams_t
{
	DECLARE_SIMPLE_DATADESC();
};

struct vphysics_save_constrainthinge_t : constraint_hingeparams_t
{
	DECLARE_SIMPLE_DATADESC();
};

struct vphysics_save_constraintsliding_t : constraint_slidingparams_t
{
	DECLARE_SIMPLE_DATADESC();
};

struct vphysics_save_constraintpulley_t : constraint_pulleyparams_t
{
	DECLARE_SIMPLE_DATADESC();
};

struct vphysics_save_constraintlength_t : constraint_lengthparams_t
{
	DECLARE_SIMPLE_DATADESC();
};

struct vphysics_save_constraintballsocket_t : constraint_ballsocketparams_t
{
	DECLARE_SIMPLE_DATADESC();
};

struct vphysics_save_constraintragdoll_t : constraint_ragdollparams_t
{
	DECLARE_SIMPLE_DATADESC();
};
