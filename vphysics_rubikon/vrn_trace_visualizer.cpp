//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#include "vrn_trace_visualizer.h"
#include "vrn_debugrender.h"
#include "vrn_source1_trace.h"
#include "vrn_util.h"
#include "rubikon/serialize.h"
#include "engine/ivdebugoverlay.h"
#include "materialsystem/imesh.h"
#include "tier1/convar.h"
#include <algorithm>
#include <atomic>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <unordered_set>
#include <vector>

static ConVar vrn_trace_record( "vrn_trace_record", "0", FCVAR_CHEAT,
	"Record every box cast against a hull to vrn_trace_record_file. Set to 0 close the file." );
static ConVar vrn_trace_record_file( "vrn_trace_record_file", "vrn_trace_record.txt", FCVAR_CHEAT,
	"The file to record traces to" );
static ConVar vrn_trace_record_caller( "vrn_trace_record_caller", "0", FCVAR_CHEAT,
	"0 = all, 1 = server only, 2 = client only." );
static ConVar vrn_tracevis_hit_only( "vrn_tracevis_hit_only", "0", FCVAR_CHEAT,
	"Only step thru casts that hit" );
static ConVar vrn_tracevis_hull( "vrn_tracevis_hull", "", FCVAR_CHEAT,
	"Only step thru casts against this hull (as the ptr dump in the file... e.g. 000001D53ADEE0). Leave blank for all hulls." );
static ConVar vrn_tracevis_play_rate( "vrn_tracevis_play_rate", "10", FCVAR_CHEAT,
	"Casts per second when playing with vrn_tracevis_play." );
static ConVar vrn_tracevis_normal_length( "vrn_tracevis_normal_length", "16", FCVAR_CHEAT,
	"Length of the normal arrows." );
static ConVar vrn_tracevis_history( "vrn_tracevis_history", "8", FCVAR_CHEAT,
	"How many casts before and after the current one to list on screen." );
static ConVar vrn_tracevis_replay_break( "vrn_tracevis_replay_break", "1", FCVAR_CHEAT,
	"Break into an attached debugger right before vrn_tracevis_replay calls HullCastBox." );
static ConVar vrn_tracevis_mesh( "vrn_tracevis_mesh", "2", FCVAR_CHEAT,
	"Draw the hull as a mesh as well as its edges. 1 = depth tested, 2 = drawn on top of everything." );

struct TraceRecordState_t
{
	std::mutex mutex;
	std::atomic<FILE*> stream{ nullptr };
	std::unordered_set<const RnHull*> hulls;

	~TraceRecordState_t()
	{
		if ( stream )
			fclose( stream );
	}
};

struct TraceVisRecord_t
{
	double time = 0;
	std::string tid, caller, hull, hullKey;
	matrix3x4_t matrix;
	Vector start, delta, extents;
	float maxFraction = 1;
	bool hit = false, startSolid = false;
	float fraction = 1;
	Vector point, solverNormal, normal;
	bool replayable = false;
	Vector solverStart{0,0,0};
	std::vector<RnVector3> solverVertices;
	std::string raw;
};

struct TraceVisHull_t
{
	std::vector<RnVector3> vertices;
	std::vector<Vector> triangles, edges;
	CSmartPtr<VRnDebugMeshSet> mesh;
	bool triedMesh = false;
};

struct TraceVisState_t
{
	std::string file;
	std::vector<TraceVisRecord_t> records;
	std::unordered_map<std::string, TraceVisHull_t> hulls;
	std::vector<int> filtered;
	std::string hullFilter;
	bool hitOnly = false;
	int index = 0;
	bool playing = false;
	double accumulator = 0, lastTime = 0;
};

static TraceRecordState_t s_TraceRecord;
static TraceVisState_t s_TraceVis;

bool VRnTraceVisualizer::IsRecording()
{
	return vrn_trace_record.GetInt() > 0 || s_TraceRecord.stream;
}

void VRnTraceVisualizer::RecordBoxCast( const RnHull* hull, const matrix3x4_t& matrix,
	const Vector& start, const Vector& delta, const Vector& extents, float maxFraction,
	bool hit, const CShapeCastResult& result, const Vector& normal,
	const Vector& solverStart, const Vector* solverVertices, int count )
{
	TraceRecordState_t& state = s_TraceRecord;
	std::lock_guard lock( state.mutex );
	FILE* file = state.stream;
	if ( vrn_trace_record.GetInt() <= 0 )
	{
		if ( file )
			fclose( state.stream.exchange( nullptr ) );

		state.hulls.clear();
		return;
	}

	// The Linux adapter identifies neither server nor client.
	int caller = vrn_trace_record_caller.GetInt();
	if ( caller == 1 || caller == 2 )
		return;

	if ( !file )
	{
		const char* path = vrn_trace_record_file.GetString();
		file = fopen( path, "a" );
		if ( !file )
		{
			Warning( "vrn_trace_record: Failed to open %s\n", path );
			vrn_trace_record.SetValue( 0 );
			return;
		}

		state.stream = file;
		state.hulls.clear();
	}

	auto write = [file]( const auto& v )
	{
		fprintf( file, " (%a %a %a)", v.x, v.y, v.z );
	};

	if ( state.hulls.insert( hull ).second )
	{
		fprintf( file, "hull=%p verts=%d", (const void*)hull, hull->vertexCount );
		for ( int i = 0; i < hull->vertexCount; ++i )
			write( hull->vertices.Get()[i] );

		fputc( '\n', file );
	}

	fprintf( file, "t=%a tid=%u caller=%s hull=%p hullmatrix=(%a %a %a %a %a %a %a %a %a %a %a %a)"
		" start=(%a %a %a) delta=(%a %a %a) ext=(%a %a %a) maxfrac=%a hit=%d startsolid=%d frac=%a"
		" point=(%a %a %a) solvernormal=(%a %a %a) normal=(%a %a %a)",
		Plat_FloatTime(), unsigned( ThreadGetCurrentId() ), "unknown", (const void*)hull,
		matrix[0][0], matrix[0][1], matrix[0][2], matrix[0][3],
		matrix[1][0], matrix[1][1], matrix[1][2], matrix[1][3],
		matrix[2][0], matrix[2][1], matrix[2][2], matrix[2][3],
		start.x, start.y, start.z, delta.x, delta.y, delta.z, extents.x, extents.y, extents.z,
		maxFraction, hit, result.startSolid, result.fraction,
		result.position.x, result.position.y, result.position.z, result.normal.x, result.normal.y,
		result.normal.z, normal.x, normal.y, normal.z );

	fprintf( file, " solverstart=(%a %a %a) solververts=%d", solverStart.x, solverStart.y, solverStart.z, count );

	for ( int i = 0; i < count; ++i )
		write( solverVertices[i] );

	fputc( '\n', file );
}

static void Unload()
{
	s_TraceVis = TraceVisState_t{};
}

void VRnTraceVisualizer::Shutdown()
{
	Unload();
}

static const TraceVisRecord_t* GetCurrentRecord()
{
	TraceVisState_t& s = s_TraceVis;
	if ( s.filtered.empty() )
		return nullptr;

	s.index = std::clamp( s.index, 0, int(s.filtered.size()) - 1 );
	return &s.records[s.filtered[s.index]];
}

static void RebuildFilter()
{
	TraceVisState_t& s = s_TraceVis;
	int old = GetCurrentRecord() ? s.filtered[s.index] : 0;
	s.hullFilter = vrn_tracevis_hull.GetString();
	s.hitOnly = vrn_tracevis_hit_only.GetBool();
	s.filtered.clear();
	for ( int i = 0; i < int(s.records.size()); ++i )
	{
		const TraceVisRecord_t& r = s.records[i];
		if ( (!s.hitOnly || r.hit) && r.hull.find( s.hullFilter ) != std::string::npos )
			s.filtered.push_back( i );
	}

	auto it = std::lower_bound( s.filtered.begin(), s.filtered.end(), old );
	s.index = it == s.filtered.end() ? 0 : int(it - s.filtered.begin());
}

static void CheckFilter()
{
	if ( s_TraceVis.hullFilter != vrn_tracevis_hull.GetString()
		|| s_TraceVis.hitOnly != vrn_tracevis_hit_only.GetBool() )
	{
		RebuildFilter();
	}
}

static bool FindField( const std::string& line, const char* name, std::string& out )
{
	std::string key = std::string(name) + '=';
	size_t pos = line.find( key );
	while ( pos != std::string::npos && pos && line[pos-1] != ' ' )
		pos = line.find( key, pos + 1 );

	if ( pos == std::string::npos )
		return false;

	pos += key.size();
	size_t end = line.find( ' ', pos );
	if ( line[pos] == '(' )
	{
		end = line.find( ')', ++pos );
		if ( end == std::string::npos )
			return false;
	}

	out.assign( line, pos, end - pos );
	return true;
}

static bool ParseFloats( const char* text, float* values, int count )
{
	for ( int i = 0; i < count; ++i )
	{
		char* end;
		values[i] = strtof( text, &end );
		if ( end == text )
			return false;

		text = end;
	}

	return true;
}

static Vector ReadVector( const std::string& line, const char* key )
{
	std::string value;
	Vector v(0,0,0);
	if ( FindField( line, key, value ) )
		ParseFloats( value.c_str(), v.Base(), 3 );

	return v;
}

static int ReadInt( const std::string& line, const char* key, int fallback = 0 )
{
	std::string value;
	return FindField( line, key, value ) ? atoi( value.c_str() ) : fallback;
}

static float ReadFloat( const std::string& line, const char* key, float fallback = 1 )
{
	std::string value;
	return FindField( line, key, value ) ? strtof( value.c_str(), nullptr ) : fallback;
}

static void ReadVertices( const std::string& line, size_t pos, std::vector<RnVector3>& points )
{
	while ( (pos = line.find( '(', pos )) != std::string::npos )
	{
		float v[3];
		if ( !ParseFloats( line.c_str() + ++pos, v, 3 ) )
			break;

		points.push_back( {v[0], v[1], v[2]} );
	}
}

static void BuildHullGeometry( TraceVisHull_t& out )
{
	if ( out.vertices.size() < 4 )
		return;

	RnHull* hull = rnCreateHull( int(out.vertices.size()), out.vertices.data() );
	if ( !hull )
		return;

	RnHull::HalfEdge* edges = hull->edges.Get();
	auto vertex = [&]( int edge )
	{
		return VrnToSource::Unitless( hull->vertices.Get()[edges[edge].origin] );
	};

	for ( int i = 0; i < hull->faceCount; ++i )
	{
		int first = hull->faceEdges.Get()[i];
		for ( int e = edges[first].next; edges[e].next != first; e = edges[e].next )
			out.triangles.insert( out.triangles.end(), {vertex(first), vertex(e), vertex(edges[e].next)} );
	}

	for ( int e = 0; e < hull->edgeCount; ++e )
	{
		if ( e < edges[e].twin )
			out.edges.insert( out.edges.end(), {vertex(e), vertex(edges[e].twin)} );
	}

	rnDestroyHull( hull );
}

static void Load( const char* path )
{
	Unload();
	FILE* file = fopen( path, "rb" );
	if ( !file )
	{
		Warning( "vrn_tracevis: Failed to open %s\n", path );
		return;
	}

	TraceVisState_t& s = s_TraceVis;
	s.file = path;
	// Appended recording sessions can reuse a hull address.
	std::unordered_map<std::string, int> generations;
	auto key = [&]( const std::string& id )
	{
		return id + "#" + std::to_string( generations[id] );
	};

	auto parse = [&]( const std::string& line )
	{
		std::string value;
		if ( line.starts_with( "hull=" ) )
		{
			FindField( line, "hull", value );
			++generations[value];
			TraceVisHull_t& hull = s.hulls[key(value)];
			ReadVertices( line, 0, hull.vertices );
			BuildHullGeometry( hull );
			return;
		}

		if ( !line.starts_with( "t=" ) || !FindField( line, "t", value ) )
			return;

		TraceVisRecord_t& r = s.records.emplace_back();
		r.raw = line;
		r.time = strtod( value.c_str(), nullptr );
		FindField( line, "tid", r.tid );
		FindField( line, "caller", r.caller );
		FindField( line, "hull", r.hull );
		r.hullKey = key( r.hull );
		SetIdentityMatrix( r.matrix );
		if ( FindField( line, "hullmatrix", value ) )
		{
			ParseFloats( value.c_str(), r.matrix.Base(), 12 );
		}
		else
		{
			Quaternion q(0,0,0,1);
			if ( FindField( line, "hullrotation", value ) )
				ParseFloats( value.c_str(), &q.x, 4 );

			QuaternionMatrix( q, ReadVector( line, "hullorigin" ), r.matrix );
		}

		r.start = ReadVector( line, "start" );
		r.delta = ReadVector( line, "delta" );
		r.extents = ReadVector( line, "ext" );
		r.maxFraction = ReadFloat( line, "maxfrac" );
		r.hit = ReadInt( line, "hit" ) != 0;
		r.startSolid = ReadInt( line, "startsolid" ) != 0;
		r.fraction = ReadFloat( line, "frac" );
		r.point = ReadVector( line, "point" );
		r.solverNormal = ReadVector( line, "solvernormal" );
		r.normal = ReadVector( line, "normal" );
		size_t pos = line.find( " solververts=" );
		if ( pos != std::string::npos && FindField( line, "solverstart", value ) )
		{
			r.solverStart = ReadVector( line, "solverstart" );
			ReadVertices( line, pos, r.solverVertices );
			r.replayable = int(r.solverVertices.size()) == ReadInt( line, "solververts" );
		}
	};

	std::string line;
	char buffer[4096];
	while ( fgets( buffer, sizeof(buffer), file ) )
	{
		line += buffer;
		if ( !line.empty() && line.back() == '\n' )
		{
			line.pop_back();
			if ( !line.empty() && line.back() == '\r' )
				line.pop_back();

			parse( line );
			line.clear();
		}
	}

	if ( !line.empty() )
		parse( line );

	fclose( file );
	RebuildFilter();
	Msg( "vrn_tracevis: Loaded %d casts against %d hulls from %s\n", int(s.records.size()), int(s.hulls.size()), path );
}

static std::vector<std::string> FormatRecordFields( const TraceVisRecord_t& r )
{
	std::vector<std::string> fields;
	auto add = [&]( const char* format, auto... args )
	{
		char buffer[256];
		snprintf( buffer, sizeof(buffer), format, args... );
		fields.emplace_back( buffer );
	};

	auto vector = [&]( const char* key, const Vector& v )
	{
		add( "(%.9g %.9g %.9g)", v.x, v.y, v.z );
		fields.back().insert( 0, key );
	};

	add( "t=%.17g", r.time );
	fields.push_back( "tid=" + r.tid );
	if ( !r.caller.empty() )
		fields.push_back( "caller=" + r.caller );

	fields.push_back( "hull=" + r.hull );
	const matrix3x4_t& m = r.matrix;
	add( "hullmatrix=(%.9g %.9g %.9g %.9g %.9g %.9g %.9g %.9g %.9g %.9g %.9g %.9g)",
		m[0][0], m[0][1], m[0][2], m[0][3], m[1][0], m[1][1], m[1][2], m[1][3], m[2][0], m[2][1], m[2][2], m[2][3] );

	vector( "start=", r.start );
	vector( "delta=", r.delta );
	vector( "ext=", r.extents );
	add( "maxfrac=%.9g", r.maxFraction );
	add( "hit=%d", r.hit );
	add( "startsolid=%d", r.startSolid );
	add( "frac=%.9g", r.fraction );
	vector( "point=", r.point );
	vector( "solvernormal=", r.solverNormal );
	vector( "normal=", r.normal );
	if ( r.replayable )
	{
		vector( "solverstart=", r.solverStart );
		add( "solververts=%d", int(r.solverVertices.size()) );
	}

	return fields;
}

static void Step( int count )
{
	CheckFilter();
	TraceVisState_t& s = s_TraceVis;
	if ( !s.filtered.empty() )
		s.index = int(std::clamp<long long>( 0LL + s.index + count, 0, s.filtered.size()-1 ));
}

CON_COMMAND( vrn_tracevis_load, "Load a vrn_trace_record file into the trace visualizer. Usage: vrn_tracevis_load [file]" )
{
	Load( args.ArgC() > 1 ? args[1] : "vrn_trace_record.txt" );
}

CON_COMMAND( vrn_tracevis_unload, "Unload the trace visualizer." )
{
	Unload();
}

CON_COMMAND( vrn_tracevis_next, "Step forward thru the casts. Usage: vrn_tracevis_next [count]" )
{
	s_TraceVis.playing = false;
	Step( std::max( 1, atoi(args[1]) ) );
}

CON_COMMAND( vrn_tracevis_prev, "Step backward thru the casts. Usage: vrn_tracevis_prev [count]" )
{
	s_TraceVis.playing = false;
	Step( -std::max( 1, atoi(args[1]) ) );
}

CON_COMMAND( vrn_tracevis_goto, "Jump to a cast (1-based, within the current filter). Usage: vrn_tracevis_goto <index>" )
{
	if ( args.ArgC() > 1 )
	{
		CheckFilter();
		s_TraceVis.playing = false;
		s_TraceVis.index = std::max( 1, atoi(args[1]) ) - 1;
		GetCurrentRecord();
	}
}

CON_COMMAND( vrn_tracevis_first, "Jump to the first cast." )
{
	CheckFilter();
	s_TraceVis.playing = false;
	s_TraceVis.index = 0;
}

CON_COMMAND( vrn_tracevis_last, "Jump to the last cast." )
{
	CheckFilter();
	s_TraceVis.playing = false;
	s_TraceVis.index = std::max( 0, int(s_TraceVis.filtered.size()) - 1 );
}

CON_COMMAND( vrn_tracevis_play, "Toggle automatically stepping thru the casts at vrn_tracevis_play_rate per second." )
{
	s_TraceVis.playing = !s_TraceVis.playing;
	s_TraceVis.accumulator = 0;
	s_TraceVis.lastTime = Plat_FloatTime();
}

CON_COMMAND( vrn_tracevis_replay, "Re-run the current cast thru HullCastBox with the exact recorded solver inputs and compare against the recorded result. Breaks into an attached debugger first if vrn_tracevis_replay_break is set." )
{
	const TraceVisRecord_t* r = GetCurrentRecord();
	if ( !r )
	{
		Msg( "vrn_tracevis_replay: no cast selected\n" );
		return;
	}

	if ( !r->replayable || r->solverVertices.empty() )
	{
		Warning( "vrn_tracevis_replay: this cast was recorded without solverstart/solververts, so it can't be replayed exactly\n" );

		return;
	}

	CShapeCastResult result;
	if ( vrn_tracevis_replay_break.GetBool() && Plat_IsInDebugSession() )
		DebuggerBreak();

	bool hit = HullCastBox( result, SourceToVrn::Unitless(r->solverStart), SourceToVrn::Unitless(r->delta),
		SourceToVrn::Unitless(r->extents), r->maxFraction, r->solverVertices.data(), int(r->solverVertices.size()) );

	auto match = []( const auto& a, const auto& b )
	{
		return memcmp( &a, &b, sizeof(a) ) ? "MISMATCH" : "match";
	};

	Msg( "vrn_tracevis_replay: cast %d hull=%s t=%.17g\n", s_TraceVis.index+1, r->hull.c_str(), r->time );

	Msg( "  %-13s recorded %d  replayed %d  %s\n", "hit", r->hit, hit, match( r->hit, hit ) );
	Msg( "  %-13s recorded %d  replayed %d  %s\n", "startsolid", r->startSolid, result.startSolid, match( r->startSolid, result.startSolid ) );

	Msg( "  %-13s recorded %.9g (%a)  replayed %.9g (%a)  %s\n", "frac", r->fraction, r->fraction,
		result.fraction, result.fraction, match( r->fraction, result.fraction ) );

	RnVector3 a = SourceToVrn::Unitless( r->solverNormal ), b = result.normal;
	Msg( "  %-13s recorded (%.9g %.9g %.9g)  replayed (%.9g %.9g %.9g)  %s\n", "solvernormal",
		a.x, a.y, a.z, b.x, b.y, b.z, match( a, b ) );
}

CON_COMMAND( vrn_tracevis_print, "Print the current cast to the console." )
{
	if ( const TraceVisRecord_t* r = GetCurrentRecord() )
	{
		std::string text;
		for ( const std::string& field : FormatRecordFields( *r ) )
		{
			if ( !text.empty() )
				text += ' ';

			text += field;
		}

		Msg( "%s\n%s\n", text.c_str(), r->raw.c_str() );
	}
}

static void DrawRecordText( IVDebugOverlay* overlay, const TraceVisRecord_t& r )
{
	const TraceVisState_t& s = s_TraceVis;
	float y = .05f;
	auto row = [&]( int red, int green, int blue, const char* text )
	{
		overlay->AddScreenTextOverlay( .02f, y, 0, red, green, blue, 255, text );
		y += .016f;
	};

	char buffer[256];
	char hull[256] = {};
	if ( !s.hullFilter.empty() )
		snprintf( hull, sizeof(hull), "  [hull %s]", s.hullFilter.c_str() );

	snprintf( buffer, sizeof(buffer), "vrn_tracevis: %s  cast %d / %d (%d total)%s%s%s",
		s.file.c_str(), s.index+1, int(s.filtered.size()), int(s.records.size()),
		s.hitOnly ? "  [hit only]" : "", hull, s.playing ? "  [playing]" : "" );

	row( 255, 255, 0, buffer );
	y += .008f;
	for ( const std::string& field : FormatRecordFields( r ) )
		row( 220, 220, 220, field.c_str() );

	y += .008f;
	if ( r.hit )
	{
		snprintf( buffer, sizeof(buffer), "result: HIT%s frac=%.9g normal.z=%.9g (%s)",
			r.startSolid ? " STARTSOLID" : "", r.fraction, r.normal.z, r.normal.z >= .7f ? "walkable" : "not walkable" );

		row( 255, 160, 60, buffer );
	}
	else
	{
		row( 120, 200, 120, "result: miss" );
	}

	y += .008f;
	row( 255, 255, 0, "history:" );
	int history = std::max( 0, vrn_tracevis_history.GetInt() );
	int last = s.index + std::min( history, int(s.filtered.size()) - 1 - s.index );
	for ( int i = std::max( 0, s.index-history ); i <= last; ++i )
	{
		const TraceVisRecord_t& h = s.records[s.filtered[i]];
		snprintf( buffer, sizeof(buffer), "%s%6d t=%.17g hull=%s hit=%d startsolid=%d frac=%.9g normal=(%.9g %.9g %.9g)",
			i == s.index ? "> " : "  ", i+1, h.time, h.hull.c_str(), h.hit, h.startSolid, h.fraction, h.normal.x, h.normal.y, h.normal.z );

		if ( i == s.index )
			row( 255, 255, 255, buffer );
		else if ( h.hit )
			row( 220, 150, 80, buffer );
		else
			row( 140, 140, 140, buffer );
	}
}

static void BuildHullMesh( TraceVisHull_t& hull )
{
	hull.triedMesh = true;
	if ( !g_pMaterialSystem || hull.triangles.empty() )
		return;

	CMatRenderContextPtr context( g_pMaterialSystem );
	static const VertexFormat_t fmt = VERTEX_POSITION | VERTEX_NORMAL | VERTEX_COLOR | VERTEX_TEXCOORD_SIZE( 0, 2 );

	IMesh* mesh = context->CreateStaticMesh( fmt, "Rubikon Trace Visualizer" );
	if ( !mesh )
		return;

	CMeshBuilder builder;
	builder.Begin( mesh, MATERIAL_TRIANGLES, 2 * int(hull.triangles.size()/3) );
	const std::vector<Vector>& v = hull.triangles;
	for ( size_t i = 0; i < v.size(); i += 3 )
	{
		Vector n = CrossProduct( v[i+1]-v[i], v[i+2]-v[i] );
		VectorNormalize( n );
		float light = DotProduct( n, Vector(.3f,.1f,.6f) );
		int shade = RoundFloatToInt( (.55f + .45f * fabsf(light)) * 255 );
		// Emit both windings so the inside remains visible with culling enabled.
		for ( int side = 0; side < 2; ++side )
		{
			for ( int j = 0; j < 3; ++j )
			{
				int corner = side && j ? 3-j : j;
				builder.Position3fv( v[i+corner].Base() );
				builder.Normal3fv( n.Base() );
				builder.TexCoord2f( 0, 0, 0 );
				builder.Color4ub( shade, shade, shade, 255 );
				builder.AdvanceVertex();
			}

			n = -n;
		}
	}

	builder.End();
	hull.mesh = new VRnDebugMeshSet;
	hull.mesh->Release();
	hull.mesh->meshes.AddToTail( mesh );
}

static void DrawHull( IVDebugOverlay* overlay, const TraceVisRecord_t& r, TraceVisHull_t& hull )
{
	int mode = vrn_tracevis_mesh.GetInt();
	if ( mode && !hull.triedMesh )
		BuildHullMesh( hull );

	if ( mode && hull.mesh.IsValid() )
	{
		DebugOverlayMeshDesc_t desc{};
		desc.pMesh = hull.mesh->meshes[0];
		desc.matTransform = r.matrix;
		desc.flDuration = -1;
		desc.bIgnoreZ = mode > 1;
		desc.colClearColor = {255,255,255,255};
		desc.colModulateColor = r.hit ? color32{255,170,90,255} : color32{160,160,170,255};
		desc.eCullMode = MATERIAL_CULLMODE_CW;
		desc.pOwner = hull.mesh.GetObject();
		overlay->DrawMesh( desc );
	}

	Vector a, b;
	for ( size_t i = 0; i < hull.edges.size(); i += 2 )
	{
		VectorTransform( hull.edges[i], r.matrix, a );
		VectorTransform( hull.edges[i+1], r.matrix, b );
		overlay->AddLineOverlay( a, b, 255, 255, 255, true, 0 );
	}

	if ( hull.edges.empty() )
	{
		Vector size(.5f,.5f,.5f);
		for ( RnVector3 p : hull.vertices )
		{
			VectorTransform( VrnToSource::Unitless(p), r.matrix, a );
			overlay->AddBoxOverlay( a, -size, size, vec3_angle, 255, 255, 255, 255, 0 );
		}
	}
}

static void DrawArrow( IVDebugOverlay* overlay, const Vector& origin, const Vector& direction,
	float length, int red, int green, int blue )
{
	if ( direction.LengthSqr() < 1e-6f )
		return;

	Vector n = direction;
	VectorNormalize( n );
	Vector end = origin + n*length;
	overlay->AddLineOverlay( origin, end, red, green, blue, true, 0 );
	Vector side = CrossProduct( n, fabsf(n.z) < .9f ? Vector(0,0,1) : Vector(1,0,0) );
	VectorNormalize( side );
	Vector up = CrossProduct( side, n );
	for ( Vector d : {side, -side, up, -up} )
		overlay->AddLineOverlay( end, end - n*(.2f*length) + d*(.1f*length), red, green, blue, true, 0 );
}

static void DrawRecord( IVDebugOverlay* overlay, const TraceVisRecord_t& r )
{
	auto it = s_TraceVis.hulls.find( r.hullKey );
	if ( it != s_TraceVis.hulls.end() )
		DrawHull( overlay, r, it->second );

	Vector end = r.start + r.delta;
	overlay->AddBoxOverlay( r.start, -r.extents, r.extents, vec3_angle, 60, 120, 255, 24, 0 );
	overlay->AddBoxOverlay( end, -r.extents, r.extents, vec3_angle, 128, 128, 128, 8, 0 );
	overlay->AddLineOverlay( r.start, end, 60, 120, 255, true, 0 );
	if ( !r.hit )
		return;

	Vector center = r.start + r.delta*r.fraction;
	if ( r.startSolid )
		overlay->AddBoxOverlay( center, -r.extents, r.extents, vec3_angle, 255, 0, 0, 48, 0 );
	else
		overlay->AddBoxOverlay( center, -r.extents, r.extents, vec3_angle, 60, 255, 60, 32, 0 );

	Vector n = r.normal;
	VectorNormalize( n );
	Vector point = center;
	if ( r.normal.LengthSqr() >= 1e-6f )
		point -= n * DotProduct( Vector(fabsf(n.x),fabsf(n.y),fabsf(n.z)), r.extents );

	Vector size(.75f,.75f,.75f);
	overlay->AddBoxOverlay( point, -size, size, vec3_angle, 255, 255, 255, 255, 0 );
	float length = vrn_tracevis_normal_length.GetFloat();
	bool walkable = r.normal.z >= .7f;
	DrawArrow( overlay, point, r.solverNormal, length, 255, 255, 0 );
	DrawArrow( overlay, point, r.normal, length*1.2f, walkable ? 255 : 60, walkable ? 60 : 255, 60 );
	if ( r.solverNormal.LengthSqr() > 0 )
	{
		Vector solver = r.solverNormal;
		VectorNormalize( solver );
		overlay->AddTextOverlayRGB( point + solver*length, 0, 0, 255, 255, 0, 255, "solvernormal" );
	}

	if ( r.normal.LengthSqr() > 0 )
		overlay->AddTextOverlayRGB( point + n*(length*1.2f), 2, 0, 255, 255, 255, 255, "normal" );
}

void VRnTraceVisualizer::Render( IVDebugOverlay* overlay )
{
	TraceVisState_t& s = s_TraceVis;
	if ( !overlay || s.records.empty() )
		return;

	CheckFilter();
	if ( s.playing )
	{
		double now = Plat_FloatTime();
		s.accumulator += (now - s.lastTime) * std::max( 0.f, vrn_tracevis_play_rate.GetFloat() );
		s.lastTime = now;
		int steps = int(std::min( s.accumulator, double(s.filtered.size()+1) ));
		if ( steps > 0 )
		{
			s.accumulator -= steps;
			Step( steps );
			if ( s.index >= int(s.filtered.size()) - 1 )
				s.playing = false;
		}
	}

	if ( const TraceVisRecord_t* r = GetCurrentRecord() )
	{
		DrawRecord( overlay, *r );
		DrawRecordText( overlay, *r );
	}
	else
	{
		overlay->AddScreenTextOverlay( .02f, .05f, 0, 255, 255, 0, 255, "vrn_tracevis: no casts match the current filter" );
	}
}
