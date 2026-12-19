//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#include "vrn_keyparser.h"
#include "filesystem_helpers.h"
#include "vrn_surfaceprops.h"
#include "vphysics/collision_set.h"
#include "tier1/strtools.h"
#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>

const char* ParseKeyvalue( const char* text, char* key, char* value )
{
	text = ParseFileInternal( text, key, nullptr, nullptr, 1024 );
	V_strlower( key );
	if ( !V_strcmp( key, "}" ) )
	{
		value[0] = 0;
		return text;
	}

	text = ParseFileInternal( text, value, nullptr, nullptr, 1024 );
	V_strlower( value );
	return text;
}

static void SetMassCenterPointer( void* data )
{
	solid_t* solid = static_cast<solid_t*>( data );
	solid->params.massCenterOverride = &solid->massCenterOverride;
}

static void SetSelfCollisions( void* data )
{
	collision_rules_t* state = static_cast<collision_rules_t*>( data );
	if ( state->rules )
		state->rules->selfCollisions = state->selfCollisions;
}

static void SetCollisionPair( void* data )
{
	collision_rules_t* state = static_cast<collision_rules_t*>( data );
	if ( state->rules && state->rules->selfCollisions && state->rules->collisionSet )
		state->rules->collisionSet->EnableCollisions( state->pair[0], state->pair[1] );
}

void collision_rules_t::SetDefaults( void* )
{
}

void collision_rules_t::ParseKeyValue( void*, const char* key, const char* value )
{
	if ( handler )
		handler->ParseKeyValue( rules, key, value );
}

// The initializer assigns field types. Keep them with the static descriptors.
// Both array orders are part of the packed format.
#define FIELD( record, member, key, kind, callback ) \
	{ key, int( offsetof( record, member ) ), parsefield_t::kind, 0, sizeof( record::member ), callback }
static const parsefield_t solidFields[] =
{
	FIELD( solid_t, index, "index", Integer, nullptr ),
	FIELD( solid_t, name, "name", String, nullptr ),
	FIELD( solid_t, parent, "parent", String, nullptr ),
	FIELD( solid_t, params.mass, "mass", Float, nullptr ),
	FIELD( solid_t, surfaceprop, "surfaceprop", String, nullptr ),
	FIELD( solid_t, massCenterOverride, "massCenterOverride", Vec3, SetMassCenterPointer ),
	FIELD( solid_t, params.damping, "damping", Float, nullptr ),
	FIELD( solid_t, params.rotdamping, "rotdamping", Float, nullptr ),
	FIELD( solid_t, params.dragCoefficient, "drag", Float, nullptr ),
	{ "rollingdrag", 0, parsefield_t::Float, 1, 0, nullptr },
	FIELD( solid_t, params.inertia, "inertia", Float, nullptr ),
	FIELD( solid_t, params.rotInertiaLimit, "rotInertiaLimit", Float, nullptr ),
	FIELD( solid_t, params.volume, "volume", Float, nullptr ),
};

static const parsefield_t fluidFields[] =
{
	FIELD( fluid_t, index, "index", Integer, nullptr ),
	FIELD( fluid_t, surfaceprop, "surfaceprop", String, nullptr ),
	FIELD( fluid_t, params.damping, "damping", Float, nullptr ),
	FIELD( fluid_t, params.surfacePlane, "surfaceplane", Plane, nullptr ),
	FIELD( fluid_t, params.currentVelocity, "currentvelocity", Vec3, nullptr ),
	FIELD( fluid_t, params.contents, "contents", Integer, nullptr ),
};

static const parsefield_t ragdollconstraintFields[] =
{
	FIELD( constraint_ragdollparams_t, parentIndex, "parent", Integer, nullptr ),
	FIELD( constraint_ragdollparams_t, childIndex, "child", Integer, nullptr ),
	FIELD( constraint_ragdollparams_t, axes[0].minRotation, "xmin", Float, nullptr ),
	FIELD( constraint_ragdollparams_t, axes[0].maxRotation, "xmax", Float, nullptr ),
	FIELD( constraint_ragdollparams_t, axes[0].torque, "xfriction", Float, nullptr ),
	FIELD( constraint_ragdollparams_t, axes[1].minRotation, "ymin", Float, nullptr ),
	FIELD( constraint_ragdollparams_t, axes[1].maxRotation, "ymax", Float, nullptr ),
	FIELD( constraint_ragdollparams_t, axes[1].torque, "yfriction", Float, nullptr ),
	FIELD( constraint_ragdollparams_t, axes[2].minRotation, "zmin", Float, nullptr ),
	FIELD( constraint_ragdollparams_t, axes[2].maxRotation, "zmax", Float, nullptr ),
	FIELD( constraint_ragdollparams_t, axes[2].torque, "zfriction", Float, nullptr ),
};

static const parsefield_t animatedfrictionFields[] =
{
	FIELD( ragdollanimatedfriction_t, minimum, "animfrictionmin", Float, nullptr ),
	FIELD( ragdollanimatedfriction_t, maximum, "animfrictionmax", Float, nullptr ),
	FIELD( ragdollanimatedfriction_t, timeIn, "animfrictiontimein", Float, nullptr ),
	FIELD( ragdollanimatedfriction_t, timeOut, "animfrictiontimeout", Float, nullptr ),
	FIELD( ragdollanimatedfriction_t, timeHold, "animfrictiontimehold", Float, nullptr ),
};

static const parsefield_t collisionrulesFields[] =
{
	{ "selfcollisions", 12, parsefield_t::Integer, 0, 4, SetSelfCollisions },
	{ "collisionpair", 8, parsefield_t::Pair, 0, 4, SetCollisionPair },
};

#undef FIELD

enum { Solid, Fluid, Constraint, Friction, Rules, StaticSolid, Unknown = 0xffff };
static const struct ParseBlock
{
	const char* name;
	const parsefield_t* fields;
	int count;
} blocks[] = {
	{ "solid", solidFields, ARRAYSIZE( solidFields ) },
	{ "fluid", fluidFields, ARRAYSIZE( fluidFields ) },
	{ "ragdollconstraint", ragdollconstraintFields, ARRAYSIZE( ragdollconstraintFields ) },
	{ "animatedfriction", animatedfrictionFields, ARRAYSIZE( animatedfrictionFields ) },
	{ "collisionrules", collisionrulesFields, ARRAYSIZE( collisionrulesFields ) },
	{ "staticsolid", solidFields, ARRAYSIZE( solidFields ) }
};

static int FindField( unsigned block, const char* key )
{
	if ( block < ARRAYSIZE( blocks ) )
	{
		for ( int i = 0; i < blocks[block].count; ++i )
		{
			if ( !V_stricmp( blocks[block].fields[i].name, key ) )
				return i;
		}
	}

	return -1;
}

static void ReadVector( const char* text, Vector& v )
{
	sscanf( text, "%f %f %f", &v.x, &v.y, &v.z );
}

static void ReadNumber( void* out, parsefield_t::Type type, const char* text )
{
	float values[4]{};
	switch ( type )
	{
		case parsefield_t::Integer:
		{
			int value = atoi( text );
			memcpy( out, &value, 4 );
			break;
		}
		case parsefield_t::Float:
			values[0] = float( atof( text ) );
			memcpy( out, values, 4 );
			break;
		case parsefield_t::Vec3:
		case parsefield_t::Plane:
			sscanf( text, "%f %f %f %f", values, values + 1, values + 2, values + 3 );
			memcpy( out, values, type == parsefield_t::Plane ? 16 : 12 );
			break;
		case parsefield_t::Pair:
		{
			const char* comma = strchr( text, ',' );
			uint32_t pair = uint32_t( atoi( text ) );
			if ( comma )
				pair |= uint32_t( atoi( comma + 1 ) ) << 16;

			memcpy( out, &pair, 4 );
			break;
		}
		case parsefield_t::String:
			break;
	}
}

template<class T>
static void Defaults( T* out, IVPhysicsKeyHandler* handler )
{
	if ( handler )
		handler->SetDefaults( out );
	else
		memset( static_cast<void*>( out ), 0, sizeof( T ) );
}

static void Surface( int* table, const char* name, const char* value )
{
	int index = atoi( value );
	if ( unsigned( index ) < 128 )
		table[index] = s_SurfaceProps.GetSurfaceIndex( name );
}

const char* CVPhysicsKeyParser::GetCurrentBlockName()
{
	return cursor ? block : nullptr;
}

bool CVPhysicsKeyParser::Finished()
{
	return !cursor;
}

void CVPhysicsKeyParser::ParseCustom( void* pCustom, IVPhysicsKeyHandler* unknownKeyHandler )
{
	if ( unknownKeyHandler )
		unknownKeyHandler->SetDefaults( pCustom );

	char key[1024]{}, value[1024]{};
	int depth = 0;

	while ( cursor )
	{
		cursor = ParseKeyvalue( cursor, key, value );
		if ( !cursor )
			return;

		if ( key[0] == '{' )
		{
			++depth;
			continue;
		}

		if ( value[0] == '{' )
		{
			++depth;
		}
		else if ( key[0] == '}' )
		{
			if ( --depth < 0 )
			{
				NextBlock();
				return;
			}

			continue;
		}

		if ( unknownKeyHandler )
			unknownKeyHandler->ParseKeyValue( pCustom, key, value );
	}
}

void CVPhysicsKeyParser::SkipBlock()
{
	ParseCustom( nullptr, nullptr );
}

void DestroyVPhysicsKeyParser( IVPhysicsKeyParser* parser )
{
	delete parser;
}

void CVPhysicsKeyParser::NextBlock()
{
	char key[1024]{}, value[1024]{};

	while ( cursor )
	{
		cursor = ParseKeyvalue( cursor, key, value );
		if ( !V_strcmp( value, "{" ) )
		{
			V_strncpy( block, key, sizeof( block ) );
			return;
		}
	}

	block[0] = 0;
}

CVPhysicsKeyParser::CVPhysicsKeyParser( const char* text )
	: cursor( text )
{
	NextBlock();
}

IVPhysicsKeyParser* CreateVPhysicsKeyParser( const char* text, bool packed )
{
	if ( packed )
		return new VRnPhysicsPackedParser( text );

	return new CVPhysicsKeyParser( text );
}

CVPhysicsKeyParser::~CVPhysicsKeyParser() = default;

bool CVPhysicsKeyParser::ReadPair( char* key, char* value )
{
	if ( !cursor )
		return false;

	cursor = ParseKeyvalue( cursor, key, value );
	return ( cursor || key[0] ) && key[0] != '}';
}

void CVPhysicsKeyParser::ParseFields( void* out, int index, IVPhysicsKeyHandler* handler )
{
	char key[1024], value[1024];
	while ( ReadPair( key, value ) )
	{
		int i = FindField( index, key );
		// Text ignores rollingdrag and leaves rotInertiaLimit to the handler.
		if ( i < 0 || ( index == Solid && !V_stricmp( key, "rotInertiaLimit" ) ) )
		{
			if ( handler )
				handler->ParseKeyValue( out, key, value );

			continue;
		}

		const parsefield_t& field = blocks[index].fields[i];
		if ( field.flags )
			continue;

		char* dest = static_cast<char*>( out ) + field.offset;
		if ( field.type == parsefield_t::String )
			V_strncpy( dest, value, field.size );
		else
			ReadNumber( dest, field.type, value );

		if ( field.callback )
			field.callback( out );

		if ( index == Constraint && strstr( key, "friction" ) )
			static_cast<constraint_ragdollparams_t*>( out )->axes[key[0] - 'x'].angularVelocity = 0;
	}

	NextBlock();
}

void CVPhysicsKeyParser::ParseSurfaceTable( int* table, IVPhysicsKeyHandler* )
{
	char key[1024], value[1024];
	while ( ReadPair( key, value ) )
		Surface( table, key, value );

	NextBlock();
}

void CVPhysicsKeyParser::ParseCollisionRules( ragdollcollisionrules_t* rules, IVPhysicsKeyHandler* handler )
{
	char key[1024], value[1024];
	while ( ReadPair( key, value ) )
	{
		if ( !V_stricmp( key, "selfcollisions" ) )
		{
			rules->selfCollisions = 0;
		}
		else if ( !V_stricmp( key, "collisionpair" ) )
		{
			if ( rules->selfCollisions && rules->collisionSet )
			{
				const char* comma = strchr( value, ',' );
				rules->collisionSet->EnableCollisions( atoi( value ), comma ? atoi( comma + 1 ) : 0 );
			}
		}
		else if ( handler )
		{
			handler->ParseKeyValue( rules, key, value );
		}
	}

	NextBlock();
}

void CVPhysicsKeyParser::ParseSolid( solid_t* out, IVPhysicsKeyHandler* handler )
{
	Defaults( out, handler );
	out->params.enableCollisions = false;
	ParseFields( out, Solid, handler );
}

void CVPhysicsKeyParser::ParseFluid( fluid_t* out, IVPhysicsKeyHandler* handler )
{
	out->index = -1;
	Defaults( out, handler );
	if ( !handler )
		V_strncpy( out->surfaceprop, "water", sizeof( out->surfaceprop ) );

	ParseFields( out, Fluid, handler );
}

void CVPhysicsKeyParser::ParseRagdollConstraint( constraint_ragdollparams_t* out, IVPhysicsKeyHandler* handler )
{
	Defaults( out, handler );
	if ( !handler )
		out->parentIndex = out->childIndex = -1;

	out->useClockwiseRotations = true;
	ParseFields( out, Constraint, handler );
}

void CVPhysicsKeyParser::ParseRagdollAnimatedFriction( ragdollanimatedfriction_t* out, IVPhysicsKeyHandler* handler )
{
	Defaults( out, handler );
	ParseFields( out, Friction, handler );
}

void VRnPhysicsPackedParser::ParseSolid( solid_t* out, IVPhysicsKeyHandler* handler )
{
	Defaults( out, handler );
	out->params.enableCollisions = false;
	ParseFields( reinterpret_cast<unsigned char*>( out ), blocks[Solid].fields, blocks[Solid].count, handler );
}

void VRnPhysicsPackedParser::ParseFluid( fluid_t* out, IVPhysicsKeyHandler* handler )
{
	Defaults( out, handler );
	ParseFields( reinterpret_cast<unsigned char*>( out ), blocks[Fluid].fields, blocks[Fluid].count, handler );
}

void VRnPhysicsPackedParser::ParseRagdollConstraint( constraint_ragdollparams_t* out, IVPhysicsKeyHandler* handler )
{
	Defaults( out, handler );
	if ( !handler )
		out->parentIndex = out->childIndex = -1;

	out->useClockwiseRotations = true;
	ParseFields( reinterpret_cast<unsigned char*>( out ), blocks[Constraint].fields, blocks[Constraint].count, handler );
}

void VRnPhysicsPackedParser::ParseRagdollAnimatedFriction( ragdollanimatedfriction_t* out, IVPhysicsKeyHandler* handler )
{
	Defaults( out, handler );
	ParseFields( reinterpret_cast<unsigned char*>( out ), blocks[Friction].fields, blocks[Friction].count, handler );
}

void CVPhysicsKeyParser::ParseVehicle( vehicleparams_t* out, IVPhysicsKeyHandler* handler )
{
	Defaults( out, handler );
	char key[1024], value[1024];
	while ( ReadPair( key, value ) )
	{
		if ( value[0] != '{' )
		{
			if ( !V_stricmp( key, "wheelsperaxle" ) )
				out->wheelsPerAxle = atoi( value );
		}
		else if ( !V_stricmp( key, "axle" ) )
		{
			if ( unsigned( out->axleCount ) < VEHICLE_MAX_AXLE_COUNT )
			{
				ParseVehicleAxle( out->axles[out->axleCount] );
				++out->axleCount;
			}
		}

		else if ( !V_stricmp( key, "body" ) )
			ParseVehicleBody( out->body );
		else if ( !V_stricmp( key, "engine" ) )
			ParseVehicleEngine( out->engine );
		else if ( !V_stricmp( key, "steering" ) )
			ParseVehicleSteering( out->steering );
		else
			SkipBlock();
	}
	NextBlock();
}

void CVPhysicsKeyParser::ParseVehicleAxle( vehicle_axleparams_t& axle )
{
	memset( &axle, 0, sizeof( axle ) );
	char key[1024], value[1024];
	while ( ReadPair( key, value ) )
	{
		if ( value[0] == '{' )
		{
			if ( !V_stricmp( key, "wheel" ) )
				ParseVehicleWheel( axle.wheels );
			else if ( !V_stricmp( key, "suspension" ) )
				ParseVehicleSuspension( axle.suspension );
			else
				SkipBlock();
		}
		else if ( !V_stricmp( key, "offset" ) )
		{
			ReadVector( value, axle.offset );
		}
		else if ( !V_stricmp( key, "wheeloffset" ) )
		{
			ReadVector( value, axle.wheelOffset );
		}
		else if ( !V_stricmp( key, "torquefactor" ) )
		{
			axle.torqueFactor = float( atof( value ) );
		}
		else if ( !V_stricmp( key, "brakefactor" ) )
		{
			axle.brakeFactor = float( atof( value ) );
		}
	}
}

void CVPhysicsKeyParser::ParseVehicleBody( vehicle_bodyparams_t& body )
{
	char key[1024], value[1024];
	while ( ReadPair( key, value ) )
	{
		if ( !V_stricmp( key, "massCenterOverride" ) )
			ReadVector( value, body.massCenterOverride );
		else if ( !V_stricmp( key, "addgravity" ) )
			body.addGravity = float( atof( value ) );
		else if ( !V_stricmp( key, "maxAngularVelocity" ) )
			body.maxAngularVelocity = float( atof( value ) );
		else if ( !V_stricmp( key, "massOverride" ) )
			body.massOverride = float( atof( value ) );
		else if ( !V_stricmp( key, "tiltforce" ) )
			body.tiltForce = float( atof( value ) );
		else if ( !V_stricmp( key, "tiltforceheight" ) )
			body.tiltForceHeight = float( atof( value ) );
		else if ( !V_stricmp( key, "countertorquefactor" ) )
			body.counterTorqueFactor = float( atof( value ) );
		else if ( !V_stricmp( key, "keepuprighttorque" ) )
			body.keepUprightTorque = float( atof( value ) );
	}
}

void CVPhysicsKeyParser::ParseVehicleWheel( vehicle_wheelparams_t& wheel )
{
	char key[1024], value[1024];
	while ( ReadPair( key, value ) )
	{
		if ( !V_stricmp( key, "radius" ) )
			wheel.radius = float( atof( value ) );
		else if ( !V_stricmp( key, "mass" ) )
			wheel.mass = float( atof( value ) );
		else if ( !V_stricmp( key, "inertia" ) )
			wheel.inertia = float( atof( value ) );
		else if ( !V_stricmp( key, "damping" ) )
			wheel.damping = float( atof( value ) );
		else if ( !V_stricmp( key, "rotdamping" ) )
			wheel.rotdamping = float( atof( value ) );
		else if ( !V_stricmp( key, "frictionscale" ) )
			wheel.frictionScale = float( atof( value ) );
		else if ( !V_stricmp( key, "material" ) )
			wheel.materialIndex = s_SurfaceProps.GetSurfaceIndex( value );
		else if ( !V_stricmp( key, "skidmaterial" ) )
			wheel.skidMaterialIndex = s_SurfaceProps.GetSurfaceIndex( value );
		else if ( !V_stricmp( key, "brakematerial" ) )
			wheel.brakeMaterialIndex = s_SurfaceProps.GetSurfaceIndex( value );
	}
}

void CVPhysicsKeyParser::ParseVehicleSuspension( vehicle_suspensionparams_t& suspension )
{
	char key[1024], value[1024];
	while ( ReadPair( key, value ) )
	{
		if ( !V_stricmp( key, "springconstant" ) )
			suspension.springConstant = float( atof( value ) );
		else if ( !V_stricmp( key, "springdamping" ) )
			suspension.springDamping = float( atof( value ) );
		else if ( !V_stricmp( key, "stabilizerconstant" ) )
			suspension.stabilizerConstant = float( atof( value ) );
		else if ( !V_stricmp( key, "springdampingcompression" ) )
			suspension.springDampingCompression = float( atof( value ) );
		else if ( !V_stricmp( key, "maxbodyforce" ) )
			suspension.maxBodyForce = float( atof( value ) );
	}
}

void CVPhysicsKeyParser::ParseVehicleEngineBoost( vehicle_engineparams_t& engine )
{
	char key[1024], value[1024];
	while ( ReadPair( key, value ) )
	{
		if ( !V_stricmp( key, "force" ) )
			engine.boostForce = float( atof( value ) );
		else if ( !V_stricmp( key, "duration" ) )
			engine.boostDuration = float( atof( value ) );
		else if ( !V_stricmp( key, "delay" ) )
			engine.boostDelay = float( atof( value ) );
		else if ( !V_stricmp( key, "maxspeed" ) )
			engine.boostMaxSpeed = float( atof( value ) );
		else if ( !V_stricmp( key, "torqueboost" ) )
			engine.torqueBoost = atoi( value ) != 0;
	}
}

void CVPhysicsKeyParser::ParseVehicleEngine( vehicle_engineparams_t& engine )
{
	char key[1024], value[1024];
	while ( ReadPair( key, value ) )
	{
		if ( value[0] == '{' )
		{
			if ( !V_stricmp( key, "boost" ) )
				ParseVehicleEngineBoost( engine );
			else
				SkipBlock();
		}
		else if ( !V_stricmp( key, "gear" ) )
		{
			if ( unsigned( engine.gearCount ) < VEHICLE_MAX_GEAR_COUNT )
				engine.gearRatio[engine.gearCount++] = float( atof( value ) );
		}
		else if ( !V_stricmp( key, "horsepower" ) )
			engine.horsepower = float( atof( value ) );
		else if ( !V_stricmp( key, "maxSpeed" ) )
		{
			engine.maxSpeed = float( atof( value ) );
		}
		else if ( !V_stricmp( key, "maxReverseSpeed" ) )
		{
			engine.maxRevSpeed = float( atof( value ) );
		}
		else if ( !V_stricmp( key, "axleratio" ) )
		{
			engine.axleRatio = float( atof( value ) );
		}
		else if ( !V_stricmp( key, "maxRPM" ) )
		{
			engine.maxRPM = float( atof( value ) );
		}
		else if ( !V_stricmp( key, "throttleTime" ) )
		{
			engine.throttleTime = float( atof( value ) );
		}
		else if ( !V_stricmp( key, "AutoTransmission" ) )
		{
			engine.isAutoTransmission = atoi( value ) != 0;
		}
		else if ( !V_stricmp( key, "shiftUpRPM" ) )
		{
			engine.shiftUpRPM = float( atof( value ) );
		}
		else if ( !V_stricmp( key, "shiftDownRPM" ) )
		{
			engine.shiftDownRPM = float( atof( value ) );
		}
		else if ( !V_stricmp( key, "autobrakeSpeedGain" ) )
		{
			engine.autobrakeSpeedGain = float( atof( value ) );
		}
		else if ( !V_stricmp( key, "autobrakeSpeedFactor" ) )
		{
			engine.autobrakeSpeedFactor = float( atof( value ) );
		}
	}
}

void CVPhysicsKeyParser::ParseVehicleSteering( vehicle_steeringparams_t& steering )
{
	char key[1024], value[1024];
	while ( ReadPair( key, value ) )
	{
		if ( !V_stricmp( key, "degreesSlow" ) )
			steering.degreesSlow = float( atof( value ) );
		else if ( !V_stricmp( key, "degreesFast" ) )
			steering.degreesFast = float( atof( value ) );
		else if ( !V_stricmp( key, "degreesBoost" ) )
			steering.degreesBoost = float( atof( value ) );
		else if ( !V_stricmp( key, "fastcarspeed" ) )
			steering.speedFast = float( atof( value ) );
		else if ( !V_stricmp( key, "slowcarspeed" ) )
			steering.speedSlow = float( atof( value ) );
		else if ( !V_stricmp( key, "slowsteeringrate" ) )
			steering.steeringRateSlow = float( atof( value ) );
		else if ( !V_stricmp( key, "faststeeringrate" ) )
			steering.steeringRateFast = float( atof( value ) );
		else if ( !V_stricmp( key, "steeringRestRateSlow" ) )
			steering.steeringRestRateSlow = float( atof( value ) );
		else if ( !V_stricmp( key, "steeringRestRateFast" ) )
			steering.steeringRestRateFast = float( atof( value ) );
		else if ( !V_stricmp( key, "throttleSteeringRestRateFactor" ) )
			steering.throttleSteeringRestRateFactor = float( atof( value ) );
		else if ( !V_stricmp( key, "boostSteeringRestRateFactor" ) )
			steering.boostSteeringRestRateFactor = float( atof( value ) );
		else if ( !V_stricmp( key, "boostSteeringRateFactor" ) )
			steering.boostSteeringRateFactor = float( atof( value ) );
		else if ( !V_stricmp( key, "steeringExponent" ) )
			steering.steeringExponent = float( atof( value ) );
		else if ( !V_stricmp( key, "turnThrottleReduceSlow" ) )
			steering.turnThrottleReduceSlow = float( atof( value ) );
		else if ( !V_stricmp( key, "turnThrottleReduceFast" ) )
			steering.turnThrottleReduceFast = float( atof( value ) );
		else if ( !V_stricmp( key, "brakeSteeringRateFactor" ) )
			steering.brakeSteeringRateFactor = float( atof( value ) );
		else if ( !V_stricmp( key, "powerSlideAccel" ) )
			steering.powerSlideAccel = float( atof( value ) );
		else if ( !V_stricmp( key, "skidallowed" ) )
			steering.isSkidAllowed = atoi( value ) != 0;
		else if ( !V_stricmp( key, "dustcloud" ) )
			steering.dustCloud = atoi( value ) != 0;
	}
}

VRnPhysicsPackedParser::VRnPhysicsPackedParser( const char* text )
{
	header = reinterpret_cast<const packedkv_t*>( text );
	if ( header->version != 256 )
		Error( "Bad packed vcollide!\n" );

	entries = reinterpret_cast<const kventry_t*>( header + 1 );
	offsets = reinterpret_cast<const uint16_t*>( entries + header->entryCount );
	strings = reinterpret_cast<const char*>( offsets + header->stringCount );
	NextBlock();
}

VRnPhysicsPackedParser::~VRnPhysicsPackedParser() = default;

bool VRnPhysicsPackedParser::Finished()
{
	return cursor >= header->entryCount;
}

void VRnPhysicsPackedParser::NextBlock()
{
	while ( !Finished() )
	{
		int i = cursor++;
		if ( entries[i].kind == kventry_t::Begin )
		{
			current = i;
			return;
		}
	}
}

const char* VRnPhysicsPackedParser::GetCurrentBlockName()
{
	return current < 0 ? nullptr : Key( entries[current] );
}

const char* VRnPhysicsPackedParser::Key( const kventry_t& entry ) const
{
	if ( entry.block >= ARRAYSIZE( blocks ) )
		return strings + offsets[entry.key];

	const ParseBlock& block = blocks[entry.block];
	return entry.kind == kventry_t::Pair ? block.fields[entry.key].name : block.name;
}

const char* VRnPhysicsPackedParser::Value( const kventry_t& entry, char* buffer ) const
{
	if ( entry.block >= ARRAYSIZE( blocks ) )
		return strings + offsets[entry.value];

	const parsefield_t& field = blocks[entry.block].fields[entry.key];
	if ( field.flags || field.type == parsefield_t::String )
		return strings + offsets[entry.value];

	const char* src = reinterpret_cast<const char*>( header ) + header->dataOffset + entry.value;
	float v[4];
	int number;
	short pair[2];
	switch ( field.type )
	{
		case parsefield_t::Integer:
			memcpy( &number, src, 4 );
			V_snprintf( buffer, 512, "%d", number );
			break;
		case parsefield_t::Float:
			memcpy( v, src, 4 );
			V_snprintf( buffer, 512, "%f", v[0] );
			break;
		case parsefield_t::Vec3:
			memcpy( v, src, 12 );
			V_snprintf( buffer, 512, "%f %f %f ", v[0], v[1], v[2] );
			break;
		case parsefield_t::Plane:
			memcpy( v, src, 16 );
			V_snprintf( buffer, 512, "%f %f %f %f ", v[0], v[1], v[2], v[3] );
			break;
		case parsefield_t::Pair:
			memcpy( pair, src, 4 );
			V_snprintf( buffer, 512, "%d,%d", pair[0], pair[1] );
			break;
		case parsefield_t::String:
			break;
	}

	return buffer;
}

void VRnPhysicsPackedParser::SkipBlock()
{
	NextBlock();
}

void VRnPhysicsPackedParser::ParseCustom( void* out, IVPhysicsKeyHandler* handler )
{
	if ( handler )
		handler->SetDefaults( out );

	int depth = 0;
	char buffer[512];
	while ( !Finished() )
	{
		const kventry_t& entry = entries[cursor++];
		if ( entry.kind == kventry_t::End )
		{
			if ( --depth < 0 )
				break;

			continue;
		}

		if ( entry.kind == kventry_t::Begin )
			++depth;

		if ( handler )
		{
			handler->ParseKeyValue( out, Key( entry ), entry.kind == kventry_t::Begin ? "{" : Value( entry, buffer ) );
		}
	}

	NextBlock();
}

void VRnPhysicsPackedParser::ParseFields( unsigned char* out, const parsefield_t* fields, int count,
                                         IVPhysicsKeyHandler* handler )
{
	while ( !Finished() )
	{
		const kventry_t& entry = entries[cursor++];
		if ( entry.kind == kventry_t::End )
			break;

		if ( entry.kind != kventry_t::Pair )
			continue;

		if ( entry.block >= ARRAYSIZE( blocks ) )
		{
			if ( handler )
				handler->ParseKeyValue( out, Key( entry ), strings + offsets[entry.value] );

			continue;
		}

		// Only write fields compatible with the caller's destination.
		if ( blocks[entry.block].fields != fields || entry.key >= count )
			continue;

		const parsefield_t& field = fields[entry.key];
		if ( field.flags )
		{
			if ( handler )
				handler->ParseKeyValue( out, field.name, strings + offsets[entry.value] );

			continue;
		}

		unsigned char* dest = out + field.offset;
		if ( field.type == parsefield_t::String )
		{
			V_strncpy( reinterpret_cast<char*>( dest ), strings + offsets[entry.value], field.size );
		}
		else
		{
			memcpy( dest, reinterpret_cast<const char*>( header ) + header->dataOffset + entry.value, field.size );
		}

		if ( field.callback )
			field.callback( out );
	}

	NextBlock();
}

void VRnPhysicsPackedParser::ParseCollisionRules( ragdollcollisionrules_t* rules, IVPhysicsKeyHandler* handler )
{
	if ( handler )
		handler->SetDefaults( rules );

	collision_rules_t state;
	state.rules = rules;
	state.handler = handler;
	ParseFields( reinterpret_cast<unsigned char*>( &state ), blocks[Rules].fields, blocks[Rules].count, &state );
}

void VRnPhysicsPackedParser::ParseSurfaceTable( int* table, IVPhysicsKeyHandler* )
{
	while ( !Finished() )
	{
		const kventry_t& entry = entries[cursor++];
		if ( entry.kind == kventry_t::End )
			break;

		if ( entry.kind == kventry_t::Pair )
			Surface( table, Key( entry ), strings + offsets[entry.value] );
	}

	NextBlock();
}

// Parsing a packed vehicle leaves the cursor unchanged.
void VRnPhysicsPackedParser::ParseVehicle( vehicleparams_t*, IVPhysicsKeyHandler* )
{
}

void TestKVs( packedkv_t*, const char* text )
{
	char key[1024], value[1024];
	int depth = 0;
	while ( text && ( text = ParseKeyvalue( text, key, value ) ) )
	{
		if ( key[0] == '{' || value[0] == '{' )
			++depth;
		else if ( key[0] == '}' && --depth < 0 )
			break;
	}
}

int CStringTable::AddString( const char* text )
{
	for ( int i = 0; i < offsets.Count(); ++i )
	{
		if ( !V_stricmp( strings.Base() + offsets[i], text ) )
			return i;
	}

	int start = strings.Count();
	int len = int( strlen( text ) ) + 1;
	if ( start + len > UINT16_MAX )
		return -1;

	strings.AddMultipleToTail( len, text );
	V_strlower( strings.Base() + start );
	return offsets.AddToTail( uint16_t( start ) );
}

char* PackVCollideText( const char* text, int /*length*/, int* size )
{
	// Consume a nul-terminated string.
	*size = 0;
	std::vector<kventry_t> entries;
	std::vector<uint16_t> stack{ Unknown };
	std::vector<uint32_t> data;
	CStringTable table;
	char key[1024], value[1024];
	while ( text )
	{
		text = ParseKeyvalue( text, key, value );
		if ( !key[0] )
			continue;

		kventry_t entry{ kventry_t::Pair, stack.back(), 0, 0 };
		if ( key[0] == '}' )
		{
			entry.kind = kventry_t::End;
			stack.pop_back();
		}
		else if ( value[0] == '{' )
		{
			entry.kind = kventry_t::Begin;
			entry.block = Unknown;
			for ( unsigned i = 0; i < ARRAYSIZE( blocks ); ++i )
			{
				if ( !V_stricmp( key, blocks[i].name ) )
				{
					entry.block = uint16_t( i );
					break;
				}
			}

			if ( entry.block == Unknown )
				entry.key = uint16_t( table.AddString( key ) );

			stack.push_back( entry.block );
		}
		else
		{
			int index = FindField( entry.block, key );
			if ( index < 0 )
			{
				entry.block = Unknown;
				entry.key = uint16_t( table.AddString( key ) );
				entry.value = uint16_t( table.AddString( value ) );
			}
			else
			{
				entry.key = uint16_t( index );
				const parsefield_t& field = blocks[entry.block].fields[index];
				if ( field.flags || field.type == parsefield_t::String )
				{
					entry.value = uint16_t( table.AddString( value ) );
				}
				else
				{
					uint32_t words[4];
					ReadNumber( words, field.type, value );
					// Scalars reuse any matching word, including vector components.
					auto it = data.end();
					if ( field.size == 4 )
						it = std::find( data.begin(), data.end(), words[0] );

					entry.value = uint16_t( 4 * ( it - data.begin() ) );
					if ( it == data.end() )
						data.insert( data.end(), words, words + field.size / 4 );
				}
			}
		}

		if ( entry.key == Unknown || entry.value == Unknown || data.size() * 4 > UINT16_MAX )
			return nullptr;

		entries.push_back( entry );
		if ( stack.empty() )
			break;
	}

	size_t entryBytes = entries.size() * sizeof( kventry_t );
	size_t offsetBytes = table.offsets.Count() * sizeof( uint16_t );
	size_t start = sizeof( packedkv_t ) + entryBytes + offsetBytes + table.strings.Count();
	start = ( start + 3 ) & ~size_t( 3 );
	if ( start > UINT16_MAX )
		return nullptr;

	packedkv_t header{ 256, uint16_t( entries.size() ), uint16_t( table.offsets.Count() ),
	                   uint16_t( data.size() * 4 ), uint16_t( start ) };

	*size = int( start + header.dataSize );
	char* result = new char[*size]{};
	memcpy( result, &header, sizeof( header ) );
	char* dest = result + sizeof( header );
	if ( entryBytes )
		memcpy( dest, entries.data(), entryBytes );

	if ( offsetBytes )
	{
		memcpy( dest + entryBytes, table.offsets.Base(), offsetBytes );
		memcpy( dest + entryBytes + offsetBytes, table.strings.Base(), table.strings.Count() );
	}

	if ( header.dataSize )
		memcpy( result + start, data.data(), header.dataSize );

	return result;
}
