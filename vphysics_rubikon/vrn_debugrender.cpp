//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#include "vrn_debugrender.h"
#include "vrn_physics.h"
#include "rubikon/world.h"
#include "vrn_object.h"
#include "vrn_util.h"
#include "vrn_trace_visualizer.h"
#include "rubikon/body.h"
#include "rubikon/shape.h"
#include "rubikon/prismaticjoint.h"
#include "rubikon/revolutejoint.h"
#include "rubikon/pulley.h"
#include "rubikon/rnmath.inl"
#include "engine/ivdebugoverlay.h"
#include "materialsystem/imesh.h"
#include "tier1/convar.h"
#include <cstdio>
#include <cstring>

static ConVar vrn_perf( "vrn_perf", "0" );
static ConVar vrn_debugrender( "vrn_debugrender", "0", FCVAR_CHEAT );
static ConVar vrn_debugrender_picture_in_picture( "vrn_debugrender_picture_in_picture", "1" );
static ConVar vrn_debugrender_clear_rt( "vrn_debugrender_clear_rt", "1" );
static ConVar vrn_debugrender_clear_depth( "vrn_debugrender_clear_depth", "1" );
static ConVar vrn_debugrender_wireframe( "vrn_debugrender_wireframe", "0" );
static ConVar vrn_debugrender_color_mode( "vrn_debugrender_color_mode", "auto", 0,
	"One of auto, shape_type, body_type, sleep, island_index, island_stamp, active_index, material." );
static ConVar vrn_debugrender_shaded( "vrn_debugrender_shaded", "1" );
static ConVar vrn_debugrender_joints( "vrn_debugrender_joints", "0", FCVAR_CHEAT, "" );
static ConVar vrn_debugrender_joint_size( "vrn_debugrender_joint_size", "4", 0,
	"Size of the joint markers drawn by vrn_debugrender_joints." );

void VRnPhysicsDebugRenderer::OnShapeRemoved( RnBody*, RnShape* shape )
{
	std::lock_guard lock( mutex );
	cache.erase( shape );
}

IVDebugOverlay* VRnPhysicsDebugRenderer::GetDebugOverlay()
{
	return s_Physics.GetDebugOverlay();
}

VRnDebugMeshSet::~VRnDebugMeshSet()
{
	if ( !g_pMaterialSystem || !meshes.Count() )
		return;

	CMatRenderContextPtr context( g_pMaterialSystem );
	for ( IMesh* mesh : meshes )
		context->DestroyStaticMesh( mesh );
}

static decltype(RnEvent::ShapeRemoved)::Delegate RemovalListener( VRnPhysicsDebugRenderer* renderer )
{
	return decltype(RnEvent::ShapeRemoved)::Delegate::Bind<VRnPhysicsDebugRenderer,
		&VRnPhysicsDebugRenderer::OnShapeRemoved>( renderer );
}

VRnPhysicsDebugRenderer::VRnPhysicsDebugRenderer()
{
	RnEvent::ShapeRemoved.Connect( RemovalListener( this ) );
}

VRnPhysicsDebugRenderer& VRnPhysicsDebugRenderer::GetInstance()
{
	static VRnPhysicsDebugRenderer renderer;
	return renderer;
}

VRnPhysicsDebugRenderer::~VRnPhysicsDebugRenderer() = default;

void VRnPhysicsDebugRenderer::Shutdown()
{
	std::lock_guard lock( mutex );
	if ( shutdown )
		return;

	shutdown = true;
	RnEvent::ShapeRemoved.Disconnect( RemovalListener( this ) );
	cache.clear();
}

using VrnToSource::Unitless;

CSmartPtr<VRnDebugMeshSet> VRnPhysicsDebugRenderer::CreateDebugMesh( const RnBody*, const RnShape* shape )
{
	if ( !g_pMaterialSystem )
		return {};

	RnShapeBuffer buffer;
	shape->GetShapeBuffer( buffer );
	if ( buffer.triangleCount <= 0 )
		return {};

	CMatRenderContextPtr context( g_pMaterialSystem );
	auto allocate = [&]
	{
		const VertexFormat_t format = VERTEX_POSITION | VERTEX_NORMAL | VERTEX_COLOR | VERTEX_TEXCOORD_SIZE( 0, 2 );

		return context->CreateStaticMesh( format, "Rubikon Debug Renderer Vertices" );
	};

	IMesh* first = allocate();
	int vertices, indices;
	context->GetMaxToRender( first, true, &vertices, &indices );
	const int capacity = vertices / 3;
	if ( capacity <= 0 )
	{
		context->DestroyStaticMesh( first );
		return {};
	}

	CSmartPtr<VRnDebugMeshSet> result( new VRnDebugMeshSet );
	result->Release();
	// CSmartPtr acquired its own reference.
	const bool smooth = buffer.normals.Count() != 0;

	auto build = [&]( int batch, int start, int count )
	{
		IMesh* mesh = batch ? allocate() : first;
		CMeshBuilder builder;
		builder.Begin( mesh, MATERIAL_TRIANGLES, count );
		for ( int i = start * 3; i < ( start + count ) * 3; i += 3 )
		{
			auto vertex = [&]( int j )
			{
				return Unitless( buffer.vertices[buffer.triangles[j]] );
			};

			Vector face = CrossProduct( vertex(i) - vertex(i+1), vertex(i+1) - vertex(i+2) );
			VectorNormalizeFast( face );
			for ( int j = i; j < i + 3; ++j )
			{
				Vector normal = smooth ? Unitless( buffer.normals[buffer.triangles[j]] ) : face;
				int shade = 255;
				if ( vrn_debugrender_shaded.GetBool() )
				{
					static const Vector light = Vector( 1, 2, 3 ) / std::sqrt( 14.0f );
					shade = RoundFloatToInt( ( 0.65f + 0.35f * DotProduct( normal, light ) ) * 255 );
				}

				builder.Position3fv( vertex(j).Base() );
				builder.Normal3fv( normal.Base() );
				builder.TexCoord2f( 0, 0, 0 );
				builder.Color4ub( shade, shade, shade, 255 );
				builder.AdvanceVertex();
			}
		}

		builder.End();
		result->meshes.AddToTail( mesh );
	};

	for ( int start = 0; start < buffer.triangleCount; start += capacity )
		build( start / capacity, start, std::min( capacity, buffer.triangleCount - start ) );

	return result;
}

template void RnDelegate<void (RnBody*, RnShape*)>::MethodProxy<
	VRnPhysicsDebugRenderer, &VRnPhysicsDebugRenderer::OnShapeRemoved>( void*, RnBody*, RnShape* );

constexpr color32 white{255,255,255,255}, red{255,0,0,255}, green{0,255,0,255};
constexpr color32 blue{0,0,255,255}, cyan{0,255,255,255}, magenta{255,0,255,255};
constexpr color32 disabled{96,96,96,255}, limitColor{255,64,64,255};

static void Line( IVDebugOverlay* overlay, const Vector& a, const Vector& b, color32 c )
{
	overlay->AddLineOverlay( a, b, c.r, c.g, c.b, true, 0 );
}

static void DrawJointCross( IVDebugOverlay* overlay, const Vector& p, const Vector& x, const Vector& y,
                     float size, const color32& color )
{
	for ( Vector offset : { x + y, x - y } )
	{
		offset *= size * (std::numbers::sqrt2_v<float> / 2);
		Line( overlay, p - offset, p + offset, color );
	}
}

static void DrawJointStar( IVDebugOverlay* overlay, const Vector& p, float size, const color32& color )
{
	for ( Vector offset : { Vector(size,0,0), Vector(0,size,0), Vector(0,0,size) } )
		Line( overlay, p - offset, p + offset, color );
}

static void DrawJoint( IVDebugOverlay* overlay, const RnJoint& joint, float size )
{
	if ( joint.type == RnJointType::Vehicle )
		return;

	const RnTransform frame = joint.GetFrame1();
	const Vector a = Unitless( frame.position ), b = Unitless( joint.GetOrigin2() );
	const Vector x = Unitless( frame.orientation.Rotate( {1,0,0} ) );
	const Vector y = Unitless( frame.orientation.Rotate( {0,1,0} ) );
	const Vector z = Unitless( frame.orientation.Rotate( {0,0,1} ) );
	auto tint = [&]( color32 c )
	{
		return joint.enabled ? c : disabled;
	};

	switch ( joint.type )
	{
		case RnJointType::Spherical:
			DrawJointStar( overlay, a, size, tint( {255,255,0,255} ) );
			break;
		case RnJointType::Revolute:
		{
			const RnRevoluteJoint& hinge = static_cast<const RnRevoluteJoint&>( joint );
			const Vector axis = z * ( 2 * size );
			Line( overlay, a - axis, a + axis, tint( {255,128,0,255} ) );
			Line( overlay, a, a + Unitless( joint.GetBasis2().Rotate( {1,0,0} ) ) * size, tint( white ) );
			if ( hinge.IsLimitEnabled() )
			{
				const RnLimit limits = hinge.GetLimit();
				for ( float angle : { limits.lower, limits.upper } )
					Line( overlay, a, a + ( x * std::cos(angle) + y * std::sin(angle) ) * size, tint( limitColor ) );
			}

			break;
		}
		case RnJointType::Prismatic:
		{
			const RnPrismaticJoint& slider = static_cast<const RnPrismaticJoint&>( joint );
			const bool limited = slider.IsLimitEnabled();
			const RnLimit limits = limited ? slider.GetLimit() : RnLimit{ -2 * size, 2 * size };
			const Vector low = a + z * limits.lower, high = a + z * limits.upper;
			Line( overlay, low, high, tint( cyan ) );
			if ( limited )
			{
				DrawJointCross( overlay, low, x, y, size * 0.5f, tint( limitColor ) );
				DrawJointCross( overlay, high, x, y, size * 0.5f, tint( limitColor ) );
			}

			DrawJointCross( overlay, b, x, y, size, tint( white ) );
			return;
		}
		case RnJointType::Rigid:
			for ( Vector offset : { x+y+z, x+y-z, x-y+z, x-y-z } )
			{
				offset *= size * std::numbers::inv_sqrt3_v<float>;
				Line( overlay, a - offset, a + offset, tint( magenta ) );
			}
			break;
		case RnJointType::Distance:
			Line( overlay, a, b, tint( green ) );
			DrawJointStar( overlay, a, size * 0.5f, tint( green ) );
			DrawJointStar( overlay, b, size * 0.5f, tint( green ) );
			return;
		case RnJointType::Pulley:
		{
			const RnPulleyJoint& pulley = static_cast<const RnPulleyJoint&>( joint );
			const Vector p = Unitless( pulley.GetGround1() ), q = Unitless( pulley.GetGround2() );
			const color32 color = tint( {128,160,255,255} );
			Line( overlay, a, p, color );
			Line( overlay, p, q, color );
			Line( overlay, q, b, color );
			DrawJointStar( overlay, p, size * 0.5f, color );
			DrawJointStar( overlay, q, size * 0.5f, color );
			return;
		}
		case RnJointType::Wheel:
			Line( overlay, a, b, tint( {255,255,128,255} ) );
			DrawJointStar( overlay, b, size * 0.5f, tint( {255,255,128,255} ) );
			return;
		default:
			DrawJointStar( overlay, a, size, tint( white ) );
			return;
	}

	if ( (a - b).LengthSqr() > 0.01f )
		Line( overlay, a, b, red );
}

static void DrawPerformance( IVDebugOverlay* overlay, RnWorld& world )
{
	const RnWorldSample& s = world.GetSample();
	float x = 0.11f, y = 0.12f;
	auto row = [&]( const char* format, auto... args )
	{
		char text[256];
		std::snprintf( text, sizeof(text), format, args... );
		overlay->AddScreenTextOverlay( x, y, 0, 255, 255, 255, 255, text );
		y += 0.02f;
	};

	auto timing = [&]( const char* format, RnWorldSample::Timing t )
	{
		row( format, t.current, t.peak );
	};

	row( "Bodies: %d (%d active)", world.bodyCount, world.activeBodies.Count() );
	row( "Contacts: %d (%d active)", world.contactCount, world.GetActiveContactList().Count() );
	row( "Joints: %d", world.jointCount );
	y = 0.19f;
	row( "Step: %6.3f (%6.3f) [ms] ", s.step.current, s.step.peak );
	x = 0.12f;
	timing( "  -Insert Pairs: %6.3f (%6.3f) [ms]", s.buildContacts );
	timing( "  -Collide: %6.3f (%6.3f) [ms]", s.collide );
	timing( "  -Solve: %6.3f (%6.3f) [ms]", s.solve );
	row( "    * Islands: %d (%d)", s.islands.current, s.islands.peak );
	timing( "    * Build islands: %6.3f (%6.3f) [ms]", s.buildIslands );
	static const char* const stages[] = {
		"    * Velocity Update: %6.3f (%6.3f) [ms]",
		"    * Prepare Constraints: %6.3f (%6.3f) [ms]",
		"    * Satisfy Constraints: %6.3f (%6.3f) [ms]",
		"    * Finalize Constraints: %6.3f (%6.3f) [ms]",
		"    * Position Update: %6.3f (%6.3f) [ms]",
		"    * Project Constraints: %6.3f (%6.3f) [ms]",
		"    * Proxy Update: %6.3f (%6.3f) [ms]",
		"    * Sleeping: %6.3f (%6.3f) [ms]",
	};

	for ( int i = 0; i < 8; ++i )
		timing( stages[i], s.island[i] );

	timing( "  -Update Pairs: %6.3f (%6.3f) [ms]", s.rebuildContacts );
	timing( "  -SolveTOI: %6.3f (%6.3f) [ms]", s.solveTOI );
	row( "    * Bodies: %d (%d)", s.toiBodies.current, s.toiBodies.peak );
	row( "    * Substeps: %d (%d)", s.toiPasses.current, s.toiPasses.peak );
}

enum class Mode { Auto, Shape, Body, Sleep, Island, Stamp, Active, Material };

static Mode ColorMode()
{
	const char* names[] = { "auto", "shape_type", "body_type", "sleep", "island_index", "island_stamp", "active_index", "material" };

	const char* name = vrn_debugrender_color_mode.GetString();
	for ( int i = 1; i < 8; ++i )
	{
		if ( !std::strcmp( name, names[i] ) )
			return Mode(i);
	}

	return Mode::Auto;
}

static color32 IndexColor( unsigned index )
{
	constexpr color32 colors[] = { {0,0,0,255}, red, green, {255,255,0,255}, blue, magenta, cyan, white };

	return colors[index & 7];
}

static color32 MeshColor( Mode mode, const RnBody& body, const RnShape& shape )
{
	CPhysicsObject* object = static_cast<CPhysicsObject*>( body.userData );
	constexpr color32 shapes[] = { blue, magenta, red, green };
	constexpr color32 bodies[] = { red, cyan, green };
	switch ( mode )
	{
		case Mode::Shape: return shapes[int(shape.type)];
		case Mode::Body: return bodies[int(body.type)];
		case Mode::Island: return IndexColor( body.islandIndex );
		case Mode::Stamp: return IndexColor( body.islandStamp );
		case Mode::Active: return body.activeIndex < 0 ? white : IndexColor( body.activeIndex );
		case Mode::Material: return object ? IndexColor( object->GetMaterialIndex() ) : white;
		case Mode::Auto:
			if ( object && ( object->IsTrigger() || object->IsFluid() ) )
				return blue;
			if ( object && ( object->GetCallbackFlags() & CALLBACK_IS_VEHICLE_WHEEL ) )
				return magenta;
			if ( body.type == RnBodyType::Kinematic )
				return cyan;
			[[fallthrough]];
		case Mode::Sleep:
			return body.type == RnBodyType::Static ? white : body.asleep ? red : green;
	}

	return white;
}

void VRnPhysicsDebugRenderer::RenderPhysicsSystem( RnWorld& world )
{
	IVDebugOverlay* overlay = GetDebugOverlay();
	if ( shutdown || !overlay )
		return;

	if ( vrn_perf.GetBool() )
		DrawPerformance( overlay, world );

	if ( !ThreadInMainThread() )
	{
		if ( !warned )
		{
			const char* message = "vrn_debugrender and vrn_tracevis only draw when physics is simulated on the main thread.\n";

			Warning( "%s", message );
			Log( "%s", message );
			warned = true;
		}

		return;
	}

	VRnTraceVisualizer::Render( overlay );
	if ( vrn_debugrender_joints.GetBool() )
	{
		const float size = std::max( 0.f, vrn_debugrender_joint_size.GetFloat() );
		for ( RnListNode<RnJoint>* node = world.joints.next; node != &world.joints; node = node->next )
			DrawJoint( overlay, *static_cast<RnJoint*>( node ), size );
	}

	std::lock_guard lock( mutex );
	if ( !vrn_debugrender.GetBool() )
	{
		cache.clear();
		return;
	}

	const Mode mode = ColorMode();
	for ( RnListNode<RnBody>* node = world.bodies.next; node != &world.bodies; node = node->next )
	{
		RnBody* body = static_cast<RnBody*>( node );
		for ( RnListNode<RnShape>* part = body->shapes.next; part != &body->shapes; part = part->next )
		{
			RnShape* shape = static_cast<RnShape*>( part );
			auto it = cache.find( shape );
			if ( it == cache.end() )
				it = cache.emplace( shape, CreateDebugMesh( body, shape ) ).first;

			VRnDebugMeshSet* set = it->second.GetObject();
			if ( !set )
				continue;

			DebugOverlayMeshDesc_t draw{};
			draw.flDuration = -1;
			draw.bIgnoreZ = false;
			draw.bWireframe = vrn_debugrender_wireframe.GetInt() == 2;
			draw.bClearRT = vrn_debugrender_clear_rt.GetBool();
			draw.bClearDepth = vrn_debugrender_clear_depth.GetBool();
			draw.colClearColor = {20,20,20,255};
			draw.eCullMode = MATERIAL_CULLMODE_CW;
			draw.bPip = vrn_debugrender_picture_in_picture.GetBool();
			draw.pOwner = set;
			draw.colModulateColor = MeshColor( mode, *body, *shape );
			QuaternionMatrix( VrnToSource::Quat( body->transform.orientation ), Unitless( body->transform.position ), draw.matTransform );

			for ( IMesh* mesh : set->meshes )
			{
				draw.pMesh = mesh;
				overlay->DrawMesh( draw );
			}
		}
	}
}
