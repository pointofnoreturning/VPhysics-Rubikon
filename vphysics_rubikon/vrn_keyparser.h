//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#pragma once

#include "vphysics_interface.h"
#include "tier1/strtools.h"
#include "vcollide_parse.h"
#include "vphysics/constraints.h"
#include "vphysics/vehicles.h"
#include "tier1/utlvector.h"
#include <cstdint>

// Both output buffers must hold 1024 bytes.
const char* ParseKeyvalue( const char* text, char* key, char* value );

// Rubikon's parser records differ from the game-side ragdoll data.
struct ragdollanimatedfriction_t
{
	float minimum, maximum, timeIn, timeOut, timeHold;
};

struct ragdollcollisionrules_t
{
	int selfCollisions;
	IPhysicsCollisionSet* collisionSet;
};

struct collision_rules_t final : IVPhysicsKeyHandler
{
	short pair[2]{};
	int selfCollisions{};
	ragdollcollisionrules_t* rules;
	IVPhysicsKeyHandler* handler;

	void SetDefaults( void* ) override;
	void ParseKeyValue( void*, const char* key, const char* value ) override;
};

struct packedkv_t
{
	uint32_t version;
	uint16_t entryCount, stringCount, dataSize, dataOffset;
};

struct kventry_t
{
	enum : uint16_t { Pair, Begin, End };
	uint16_t kind, block, key, value;
};

struct parsefield_t
{
	enum Type { Integer = 1, Float, Vec3, String, Pair, Plane };
	const char* name;
	int offset;
	Type type;
	int flags;
	int size;
	void (*callback)( void* );
};

class CStringTable
{
public:
	int AddString( const char* text );
	CUtlVector<uint16_t> offsets;
	CUtlVector<char> strings;
};

class CVPhysicsKeyParser final : public IVPhysicsKeyParser
{
public:
	explicit CVPhysicsKeyParser( const char* text );
	~CVPhysicsKeyParser() override;
	const char* GetCurrentBlockName() override;
	bool Finished() override;
	void ParseSolid( solid_t*, IVPhysicsKeyHandler* ) override;
	void ParseFluid( fluid_t*, IVPhysicsKeyHandler* ) override;
	void ParseRagdollConstraint( constraint_ragdollparams_t*, IVPhysicsKeyHandler* ) override;
	void ParseSurfaceTable( int*, IVPhysicsKeyHandler* ) override;
	void ParseCustom( void*, IVPhysicsKeyHandler* ) override;
	void ParseVehicle( vehicleparams_t*, IVPhysicsKeyHandler* ) override;
	void SkipBlock() override;

	void ParseCollisionRules( ragdollcollisionrules_t*, IVPhysicsKeyHandler* );
	void ParseRagdollAnimatedFriction( ragdollanimatedfriction_t*, IVPhysicsKeyHandler* );
	void NextBlock();

private:
	void ParseVehicleBody( vehicle_bodyparams_t& );
	void ParseVehicleEngine( vehicle_engineparams_t& );
	void ParseVehicleEngineBoost( vehicle_engineparams_t& );
	void ParseVehicleSteering( vehicle_steeringparams_t& );
	void ParseVehicleAxle( vehicle_axleparams_t& );
	void ParseVehicleWheel( vehicle_wheelparams_t& );
	void ParseVehicleSuspension( vehicle_suspensionparams_t& );
	bool ReadPair( char* key, char* value );
	void ParseFields( void* out, int blockIndex, IVPhysicsKeyHandler* handler );

	const char* cursor;
	char block[1024];
};

class VRnPhysicsPackedParser final : public IVPhysicsKeyParser
{
public:
	explicit VRnPhysicsPackedParser( const char* text );
	~VRnPhysicsPackedParser() override;
	const char* GetCurrentBlockName() override;
	bool Finished() override;
	void ParseSolid( solid_t*, IVPhysicsKeyHandler* ) override;
	void ParseFluid( fluid_t*, IVPhysicsKeyHandler* ) override;
	void ParseRagdollConstraint( constraint_ragdollparams_t*, IVPhysicsKeyHandler* ) override;
	void ParseSurfaceTable( int*, IVPhysicsKeyHandler* ) override;
	void ParseCustom( void*, IVPhysicsKeyHandler* ) override;
	void ParseVehicle( vehicleparams_t*, IVPhysicsKeyHandler* ) override;
	void SkipBlock() override;

	void ParseCollisionRules( ragdollcollisionrules_t*, IVPhysicsKeyHandler* );
	void ParseRagdollAnimatedFriction( ragdollanimatedfriction_t*, IVPhysicsKeyHandler* );
	void NextBlock();

private:
	const char* Key( const kventry_t& entry ) const;
	const char* Value( const kventry_t& entry, char* buffer ) const;
	void ParseFields( unsigned char* out, const parsefield_t* fields, int count, IVPhysicsKeyHandler* handler );

	const packedkv_t* header;
	const kventry_t* entries;
	const uint16_t* offsets;
	const char* strings;
	int cursor = 0;
	int current = -1;
};

void DestroyVPhysicsKeyParser( IVPhysicsKeyParser* parser );
IVPhysicsKeyParser* CreateVPhysicsKeyParser( const char* text, bool packed );
// The caller owns the returned new[] buffer.
char* PackVCollideText( const char* text, int length, int* size );
void TestKVs( packedkv_t*, const char* text );
