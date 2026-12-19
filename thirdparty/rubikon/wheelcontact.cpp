//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#include "rubikon/wheelcontact.h"
#include "constraintsizes.h"
#include "contactsolver.inl"
#include "solver.inl"
#include "contactgeometry.h"
#include "geometry.h"
#include "rubikon/body.h"
#include "rubikon/geometry.inl"
#include "rubikon/hullshape.h"
#include "meshcontact.h"
#include "rubikon/meshshape.h"
#include "capsuleshape.h"
#include "rubikon/sphereshape.h"
#include "rubikon/vehicle.h"
#include <functional>
#include <new>

using Extra = RnWheelManifoldExtraData;
using Row = RnWheelContactConstraint;

int gWheelContactConstraintSize = rnConstraintStride<RnWheelContactConstraint>();

static RnVector3 TangentImpulse( const RnManifold& m, const float* impulses )
{
	return m.tangents[0] * impulses[0] + m.tangents[1] * impulses[1];
}

static int ShapeIndex( const RnShape* shape )
{
	RnListNode<RnShape>* head = &shape->body->shapes;
	int index = 0;

	for ( RnListNode<RnShape>* node = head->next; node != head; node = node->next, ++index )
		if ( node == shape )
			return index;

	return -1;
}

void ProjectDragImpulses( const RnManifold& old, const RnManifold& current, Extra& e )
{
	RnVector3 drag = TangentImpulse( old, e.dragImpulses );

	for ( int i = 0; i < 2; ++i )
		e.dragImpulses[i] = drag.Dot( current.tangents[i] );
}

float RnWheelContact::ComputeTOI( const RnSweep&, const RnSweep&, float )
{
	return 1;
}

RnVector3 CalcWheelSupport( const RnVector3& center, const RnVector3& direction, const RnVector3& x, const RnVector3& z, float radius, float halfThickness )
{
	RnVector3 radial = x * direction.Dot( x ) + z * direction.Dot( z );
	float length = radial.Length();
	RnVector3 offset = direction * halfThickness;

	if ( length > RnGeometryMath::ZeroThreshold )
		offset += radial * ((radius - halfThickness)/length);

	return center + offset;
}

RnWheelContact::RnWheelContact( RnWorld* owner, RnShape* a, RnShape* b )
	: RnContact( owner, RnContactType::Wheel, a, b )
{
	vehicle = rnFindVehicle( bodies[0], &wheelIndex );
	wheelShape1 = vehicle != nullptr;

	if ( !vehicle )
		vehicle = rnFindVehicle( bodies[1], &wheelIndex );
}

RnWheelContact::~RnWheelContact() = default;

bool RnWheelContact::IsWheelShape1() const
{
	return wheelShape1;
}

RnVehicle* RnWheelContact::GetVehicle() const
{
	return vehicle;
}

int RnWheelContact::GetWheelIndex() const
{
	return wheelIndex;
}

void Extra::SetHullFeature( const RnHull& shape, const RnTransform& pose, const RnVector3& worldPoint )
{
	point = worldPoint;
	hull = &shape;
	transform = pose;
}

void Extra::AddHullFace( int face )
{
	if ( faceCount < 4 )
		faces[faceCount++] = static_cast<unsigned char>( face );
}

bool IsFeatureOnFace( const Extra& e, const RnVector3* polygon, int count, const RnVector3& normal )
{
	if ( count < 3 || std::abs( normal.Dot( e.point - polygon[0] ) ) > RnGeometryMath::LinearSlop )
		return false;

	if ( e.feature == Extra::Edge && std::abs( normal.Dot( e.edgeDirection ) ) > 0.052335959f ) // sin(3 degrees)
		return false;

	for ( int i = 0; i < count; ++i )
	{
		RnVector3 out = (polygon[(i+1)%count] - polygon[i]).Cross( normal ).Unit();

		if ( out.Dot( e.point - polygon[i] ) > RnGeometryMath::LinearSlop )
			return false;
	}

	return true;
}

bool IsFeatureOnVoidedFaces( const Extra& e, const Extra& owner )
{
	if ( !owner.hull )
	{
		const RnVector3 (&p)[3] = owner.triangle;
		RnVector3 n = (p[1] - p[0]).Cross( p[2] - p[0] ).Unit();
		return n.LengthSquared() > 0 && IsFeatureOnFace( e, p, 3, n );
	}

	const RnHull& h = *owner.hull;
	RnArray<RnVector3> polygon;

	for ( int i = 0; i < owner.faceCount; ++i )
	{
		int face = owner.faces[i];
		int start = h.faceEdges.Get()[face];
		int index = start;
		polygon.clear();
		do
		{
			const RnHull::HalfEdge& edge = h.edges.Get()[index];
			polygon.PushBack( owner.transform.TransformPoint( h.vertices.Get()[edge.origin] ) );
			index = edge.next;
		} while ( index != start );

		RnVector3 n = owner.transform.orientation.Rotate( h.planes.Get()[face].normal );

		if ( IsFeatureOnFace( e, polygon.data(), int(polygon.size()), n ) )
			return true;
	}

	return false;
}

void ClassifyHullFeatureFromSATCache( const RnContactCache& cache, const RnHull& h, const RnTransform& t,
                                      const RnManifold& m, Extra& e )
{
	e.SetHullFeature( h, t, t.TransformPoint( m.points[0].localPointB ) );

	const RnSATCache& sat = cache.sat;

	if ( sat.kind == RnSATCache::FaceA )
	{
		e.feature = Extra::Face;
		e.AddHullFace( sat.first );
	}
	else if ( sat.kind == RnSATCache::Edges )
	{
		const RnHull::HalfEdge& a = h.edges.Get()[sat.first];
		const RnHull::HalfEdge& b = h.edges.Get()[a.twin];
		e.feature = Extra::Edge;
		e.edgeDirection = t.orientation.Rotate( (h.vertices.Get()[b.origin] - h.vertices.Get()[a.origin]).Unit() );

		e.AddHullFace( a.face );
		e.AddHullFace( b.face );
	}
	else
	{
		RnVector3 n = t.InverseRotate( -m.normal );
		int f = h.FindSupportFace( n );

		if ( n.Dot( h.planes.Get()[f].normal ) >= 0.99862951f ) // cos(3 degrees)
		{
			e.feature = Extra::Face;
			e.AddHullFace( f );
		}
	}
}

void RnWheelContact::ClassifyTriangleFeature( const RnBVH& mesh, const RnVector3&, const RnTransform& t,
                                             const RnManifold& m, Extra& e ) const
{
	const RnManifoldPoint& p = m.points[0];

	if ( !p.triangleFeature )
		return;

	const RnBVH::Triangle& tri = mesh.triangles.Get()[p.triangleIndex];

	for ( int i = 0; i < 3; ++i )
		e.triangle[i] = t.TransformPoint( mesh.vertices.Get()[tri.indices[i]].position );

	e.point = t.TransformPoint( p.localPointB );
	int edge = p.triangleFeature - 4;

	if ( edge >= 0 && edge < 3 )
	{
		e.feature = Extra::Edge;
		e.edgeDirection = (e.triangle[(edge+1)%3] - e.triangle[edge]).Unit();
	}
	else
	{
		e.feature = p.triangleFeature == 7 ? Extra::Face : Extra::Vertex;
	}
}

float RnWheelContact::ComputeOriginalManifoldSeparation( int index ) const
{
	const RnManifold& m = manifolds[index];
	float gap = FLT_MAX;

	for ( int i = 0; i < m.pointCount; ++i )
	{
		RnVector3 a = bodies[0]->transform.TransformPoint( m.points[i].localPointA );
		RnVector3 b = bodies[1]->transform.TransformPoint( m.points[i].localPointB );
		gap = std::min( gap, (b - a).Dot( extra[index].originalNormal ) );
	}

	return gap;
}

bool RnWheelContact::IsManifoldCulled( int index ) const
{
	return extra[index].culled;
}

bool RnWheelContact::RnWheelManifold::IsOrderedBefore( const RnWheelManifold& other ) const
{
	int i = contact->wheelShape1, j = other.contact->wheelShape1;
	RnBody* a = contact->bodies[i];
	RnBody* b = other.contact->bodies[j];

	if ( a != b )
		return a->activeIndex != b->activeIndex
			? a->activeIndex < b->activeIndex
			: std::less<RnBody*>{}( a, b );

	int x = ShapeIndex( contact->shapes[i] ), y = ShapeIndex( other.contact->shapes[j] );
	return x != y ? x < y : index < other.index;
}

void RnWheelContact::CullSeamManifold( const RnWheelManifold& from, const RnWheelManifold& to )
{
	RnManifold& a = from.contact->manifolds[from.index];
	RnManifold& b = to.contact->manifolds[to.index];
	RnWheelManifoldExtraData& ea = from.contact->extra[from.index];
	RnWheelManifoldExtraData& eb = to.contact->extra[to.index];
	ea.culled = true;
	float total = 0;

	for ( int i = 0; i < a.pointCount; ++i )
	{
		total += a.points[i].normalImpulse;
		a.points[i].normalImpulse = 0;
	}

	for ( int i = 0; i < b.pointCount; ++i )
		b.points[i].normalImpulse += total/b.pointCount;

	RnVector3 friction = TangentImpulse( a, a.tangentImpulses );
	ProjectDragImpulses( a, b, ea );

	for ( int i = 0; i < 2; ++i )
	{
		b.tangentImpulses[i] += friction.Dot( b.tangents[i] );
		eb.dragImpulses[i] += ea.dragImpulses[i];
		a.tangentImpulses[i] = ea.dragImpulses[i] = 0;
	}
}

void RnWheelContact::CullSeamManifolds( RnBody& wheel )
{
	RnArray<RnWheelManifold> all;
	RnArray<int> owners, candidates, root;
	RnArray<float> gaps;

	for ( RnListNode<RnShape>* s = wheel.shapes.next; s != &wheel.shapes; s = s->next )
		for ( RnContactEdge* edge = wheel.contacts; edge; edge = edge->next )
		{
			RnContact* base = edge->contact;

			if ( base->type != RnContactType::Wheel || ( base->shapes[0] != s && base->shapes[1] != s )
			     || base->shapes[0]->IsSensor() || base->shapes[1]->IsSensor() )
				continue;
			RnWheelContact* c = static_cast<RnWheelContact*>( base );

			for ( int i = 0; i < int(c->extra.size()); ++i )
			{
				RnWheelManifoldExtraData& e = c->extra[i];
				e.culled = false;
				int id = int(all.size());
				all.PushBack( { c, i } );
				gaps.PushBack( c->ComputeOriginalManifoldSeparation( i ) );
				root.PushBack( id );

				if ( e.feature == Extra::Face )
					owners.PushBack( id );
				else if ( e.feature == Extra::Edge || e.feature == Extra::Vertex )
					candidates.PushBack( id );
			}
		}

	std::stable_sort( candidates.begin(), candidates.end(), [&]( int a, int b ) {
		return gaps[a] != gaps[b] ? gaps[a] < gaps[b] : all[a].IsOrderedBefore( all[b] );
	} );

	auto data = [&]( int i ) -> const Extra& { return all[i].contact->extra[all[i].index]; };

	for ( int i : candidates )
	{
		for ( int j : owners )
			if ( IsFeatureOnVoidedFaces( data(i), data(j) ) )
			{
				root[i] = root[j];
				CullSeamManifold( all[i], all[root[i]] );
				break;
			}

		owners.PushBack( i );
	}
}

void RnWheelContact::ModifyLeverArms( const RnVector3& normal, RnVector3& ra, RnVector3& rb ) const
{
	vehicle->GetTires().ModifyContactLeverArm( vehicle->GetBodies(), wheelIndex, normal, wheelShape1 ? ra : rb );
}

int RnWheelContact::LoadVelocityConstraints( unsigned char* buffer, RnVector3* velocities, int ia, int ib, float dt, bool warm )
{
	RnBody* a = bodies[0];
	RnBody* b = bodies[1];
	bool soft = RnContactSolver::SoftContact( a, b ) && dt > 0;
	float restitution = std::sqrt( std::clamp( shapes[0]->material.restitution*shapes[1]->material.restitution, 0.f, 1.f ) );

	int bytes = 0;

	for ( RnManifold* m = manifolds.first; m != manifolds.last; ++m )
	{
		if ( !m->pointCount )
			continue;

		Row& c = *new (buffer + bytes) Row{};
		bytes += gWheelContactConstraintSize;
		c.indexA = ia;
		c.indexB = ib;
		c.wheel = wheelShape1 ? ia : ib;
		c.other = wheelShape1 ? ib : ia;
		c.wheelIndex = wheelIndex;

		if ( IsManifoldCulled( int(m-manifolds.first) ) )
			continue;

		c.pointCount = m->pointCount;

		for ( int i = 0; i < c.pointCount; ++i )
		{
			const RnManifoldPoint& point = m->points[i];
			RnVector3 pa = a->transform.TransformPoint( point.localPointA );
			RnVector3 pb = b->transform.TransformPoint( point.localPointB );
			RnVector3 ra = pa - a->worldMassCenter, rb = pb - b->worldMassCenter;
			ModifyLeverArms( m->normal, ra, rb );

			RnContactConstraint::Point& p = c.points[i];
			float k = RnContactSolver::PreparePoint( p, a, b, m->normal, ra, rb );
			float gap = (pb - pa).Dot( p.normal ) - RnContactSolver::Skin( shapes[0] ) - RnContactSolver::Skin( shapes[1] );

			if ( gap > 0 )
			{
				p.bias = gap/dt;
			}
			else
			{
				if ( soft && k > 0 )
				{
					float omega = RnGeometryMath::TwoPi*std::min( 15.f, 0.5f/dt );
					float mass = RnGeometryMath::ReciprocalOrZero( k ), spring = omega*omega*mass*dt;
					p.softness = 1/(dt*(20*omega*mass + spring));
					p.bias = spring*p.softness*std::min( 0.f, gap + RnGeometryMath::LinearSlop );
				}

				RnVector3 dv = b->linearVelocity + b->angularVelocity.Cross( rb ) - a->linearVelocity - a->angularVelocity.Cross( ra );

				float speed = dv.Dot( p.normal );

				if ( speed < -40 )
					p.bias += restitution*speed;
			}

			p.mass = RnGeometryMath::ReciprocalOrZero( k + p.softness );

			if ( warm )
			{
				p.impulse = point.normalImpulse;
				RnContactSolver::ApplyNormal( velocities + 2*ia, velocities + 2*ib, p, p.impulse );
			}
		}
	}

	// Tire slip uses velocities after all normal rows have been warm started.
	int offset = 0;

	for ( RnManifold* m = manifolds.first; m != manifolds.last; ++m )
	{
		if ( !m->pointCount )
			continue;

		Row& c = *reinterpret_cast<Row*>( buffer + offset );
		offset += gWheelContactConstraintSize;

		if ( c.pointCount )
			vehicle->GetTires().LoadTireFrictionConstraint( vehicle->GetBodies(), this, *m, extra[m-manifolds.first], velocities, c );
	}

	if ( warm )
		for ( int i = 0; i < bytes; i += gWheelContactConstraintSize )
		{
			Row& c = *reinterpret_cast<Row*>( buffer + i );

			if ( c.pointCount )
				RnVehicleTires::WarmstartTireFrictionConstraint( c, velocities );
		}

	return bytes;
}

int RnWheelContact::SolveVelocityConstraints( unsigned char* buffer, RnVector3* velocities )
{
	int bytes = 0;

	for ( RnManifold* m = manifolds.first; m != manifolds.last; ++m )
	{
		if ( !m->pointCount )
			continue;

		Row& c = *reinterpret_cast<Row*>( buffer + bytes );
		bytes += gWheelContactConstraintSize;

		if ( !c.pointCount )
			continue;

		RnVehicleTires::SolveTireFrictionConstraint( c, velocities );

		RnVector3* a = velocities + 2*c.indexA;
		RnVector3* b = velocities + 2*c.indexB;

		for ( int i = 0; i < c.pointCount; ++i )
		{
			RnContactConstraint::Point& p = c.points[i];
			float speed = RnSolverMath::RelativeVelocity( a, b, p.offsetA, p.offsetB ).Dot( p.normal );
			float old = p.impulse;
			p.impulse = std::max( 0.f, old - p.mass*(speed + p.bias + p.softness*old) );
			RnContactSolver::ApplyNormal( a, b, p, p.impulse-old );
		}
	}

	return bytes;
}

int RnWheelContact::SaveVelocityConstraints( unsigned char* buffer )
{
	int bytes = 0;

	for ( RnManifold* m = manifolds.first; m != manifolds.last; ++m )
	{
		if ( !m->pointCount )
			continue;

		const Row& c = *reinterpret_cast<Row*>( buffer + bytes );
		bytes += gWheelContactConstraintSize;
		RnWheelManifoldExtraData& e = extra[m-manifolds.first];

		if ( c.pointCount )
			vehicle->GetTires().SaveTireFrictionConstraint( vehicle->GetBodies(), c, *m, e );
		else
			for ( int i = 0; i < 2; ++i )
				m->tangentImpulses[i] = e.dragImpulses[i] = 0;

		for ( int i = 0; i < m->pointCount; ++i )
			m->points[i].normalImpulse = c.pointCount ? c.points[i].impulse : 0;
	}

	return bytes;
}

bool RnWheelContact::ProjectPositionConstraints( float factor )
{
	RnBody* a = bodies[0];
	RnBody* b = bodies[1];

	if ( RnContactSolver::SoftContact( a, b ) )
		return true;

	float worst = 0;

	for ( RnManifold* m = manifolds.first; m != manifolds.last; ++m )
	{
		if ( IsManifoldCulled( int(m-manifolds.first) ) )
			continue;

		for ( int i = 0; i < m->pointCount; ++i )
		{
			RnVector3 pa = a->transform.TransformPoint( m->points[i].localPointA );
			RnVector3 pb = b->transform.TransformPoint( m->points[i].localPointB );
			float gap = (pb - pa).Dot( m->normal ) - RnContactSolver::Skin( shapes[0] ) - RnContactSolver::Skin( shapes[1] );
			worst = std::min( worst, gap );
			float error = std::clamp( factor*(gap + RnGeometryMath::LinearSlop), -8.f, 0.f );
			if ( error >= 0 )
				continue;

			RnContactSolver::Point p;
			float k = RnContactSolver::PreparePoint( p, a, b, m->normal, pa - a->worldMassCenter, pb - b->worldMassCenter );
			if ( !(k*k > RnGeometryMath::ZeroThreshold) )
				continue;

			RnVector3 push = m->normal * (-error / k);
			a->ApplyLinearPushAt( -push, p.offsetA );
			b->ApplyLinearPushAt( push, p.offsetB );
		}
	}

	return worst > -1.5f * RnGeometryMath::LinearSlop;
}

void RnWheelContact::ModifyContactPlane( const RnTransform& other, const RnVector3& left, RnManifold& m )
{
	const RnManifoldPoint& p = m.points[0];
	RnVector3 worldPoint = other.TransformPoint( wheelShape1 ? p.localPointB : p.localPointA );
	RnVector3 n = wheelShape1 ? -m.normal : m.normal;
	const RnVehicleBodies& vb = vehicle->GetBodies();
	vehicle->GetTires().ModifyContactNormal( vb, wheelIndex, worldPoint, n );
	m.normal = wheelShape1 ? -n : n;
	auto project = [&]( RnVector3 v ) {
		float d = n.LengthSquared();
		return d > 0 ? (v - n * (v.Dot( n )/d)).Unit() : RnVector3{};
	};

	if ( std::abs( n.Dot( left ) ) > 0.999f )
	{
		m.tangents[1] = project( left.Cross( vb.GetChassisUp() ).Unit() );
		m.tangents[0] = n.Cross( m.tangents[1] );
	}
	else
	{
		m.tangents[0] = project( left );
		m.tangents[1] = m.tangents[0].Cross( n );
	}
}

struct WheelGeometry
{
	WheelGeometry( const RnVehicle& vehicle, int i )
		: pose{ vehicle.bodies.GetWheelCenter(i), vehicle.bodies.GetWheelPlaneOrientation(i) }
		, x( pose.orientation.Rotate( {1,0,0} ) )
		, left( pose.orientation.Rotate( {0,1,0} ) )
		, z( pose.orientation.Rotate( {0,0,1} ) )
		, radius( vehicle.bodies.GetWheelRadius(i) )
		, halfThickness( vehicle.bodies.GetWheelHalfThickness(i) )
		, cast( radius*vehicle.GetWheelCastDistAsFractionOfRadius() )
		, proxy( vehicle.bodies.GetWheelGJKHullVertexCount(i), vehicle.bodies.GetWheelGJKHullVertices(i) )
	{
	}

	RnVector3 Support( RnVector3 direction ) const
	{
		return CalcWheelSupport( pose.position, direction, x, z, radius, halfThickness );
	}

	RnTransform pose;
	RnVector3 x, left, z;
	float radius, halfThickness, cast;
	RnGJKProxy proxy;
};

static void Flip( RnManifold& m )
{
	m.normal = -m.normal;

	for ( int i = 0; i < m.pointCount; ++i )
		std::swap( m.points[i].localPointA, m.points[i].localPointB );
}

static void ClassifyHullPoint( const RnHull& hull, const RnTransform& pose, RnVector3 point, Extra& e )
{
	e.SetHullFeature( hull, pose, point );

	RnVector3 local = pose.InverseTransformPoint( point );
	const RnPlane3* planes = hull.planes.Get();

	for ( int i = 0; i < hull.faceCount; ++i )
		if ( std::abs( planes[i].normal.Dot( local ) - planes[i].distance ) <= RnGeometryMath::LinearSlop )
			e.AddHullFace( i );

	if ( e.faceCount == 1 )
	{
		e.feature = Extra::Face;
	}
	else if ( e.faceCount == 2 )
	{
		e.feature = Extra::Edge;
		e.edgeDirection = pose.orientation.Rotate( planes[e.faces[0]].normal.Cross( planes[e.faces[1]].normal ).Unit() );
	}
	else if ( e.faceCount > 2 )
	{
		e.feature = Extra::Vertex;
	}
}

void RnWheelContact::AddConvexManifold( const RnTransform& a, const RnTransform& b, const RnShape* other, const RnVector3& left, const RnGJKQuery& q )
{
	const WheelGeometry w( *vehicle, wheelIndex );
	RnVector3 n = (q.pointB - q.pointA).Unit();
	RnVector3 pa = w.Support( n );
	RnVector3 pb = q.pointB;
	Extra e{};

	if ( other->type == RnShapeType::Hull )
	{
		ClassifyHullPoint( *static_cast<const RnHullShape*>(other)->GetHull(), b, pb, e );

		if ( e.feature == Extra::Face )
			pb = pa + n * (pb - pa).Dot( n );
	}
	else
	{
		pb -= n * other->GetTOIProxy().GetRadius();
	}

	RnManifold m{};
	rnClearManifold( m );
	m.normal = n;
	m.worldPoint = (pa + pb) * 0.5f;
	bool reuse = manifolds.Count() == 1 && manifolds[0].pointCount == 1;
	RnContactGeometry::AddPoint( m, a, pa, b, pb, -1, ~0u, reuse ? manifolds[0].points[0].normalImpulse : -1 );

	if ( !wheelShape1 )
		Flip( m );

	e.originalNormal = m.normal;
	ModifyContactPlane( b, left, m );

	if ( reuse )
	{
		rnProjectFriction( m, manifolds[0] );
		std::copy_n( extra[0].dragImpulses, 2, e.dragImpulses );
		ProjectDragImpulses( manifolds[0], m, e );
	}

	manifolds.assign( 1, m );
	extra.assign( 1, e );
}

void RnWheelContact::CollideWheelConvex( RnShape* wheel, RnShape* other, const RnTransform& a, const RnTransform& b )
{
	const WheelGeometry w( *vehicle, wheelIndex );
	RnGJKQuery q = rnGJK( w.pose, w.proxy, b, other->GetGJKProxy(), cache.simplex, 32 );

	if ( q.distance > 100*FLT_EPSILON )
	{
		float skin = other->type == RnShapeType::Hull
			? RnGeometryMath::HullRadius
			: other->GetTOIProxy().GetRadius();

		if ( q.distance <= w.halfThickness + skin + w.cast )
			return AddConvexManifold( a, b, other, w.left, q );
	}
	else if ( wheel->type == RnShapeType::Hull )
	{
		// The overlap fallback clips the other shape against the physical wheel hull.
		const RnHull* hull = static_cast<RnHullShape*>(wheel)->GetHull();
		RnManifold m{};
		rnClearManifold( m );

		bool reuse = !manifolds.empty();

		if ( reuse )
		{
			m = manifolds[0];

			if ( wheelShape1 )
				Flip( m );
		}

		if ( other->type == RnShapeType::Hull )
			rnCollide( m, b, static_cast<RnHullShape*>(other)->GetHull(), a, hull, cache.sat, -1 );
		else if ( other->type == RnShapeType::Capsule )
			rnCollide( m, b, static_cast<RnCapsuleShape*>(other)->GetCapsule(), a, hull, -1 );
		else
			m.pointCount = 0;

		if ( m.pointCount )
		{
			if ( wheelShape1 )
				Flip( m );

			Extra e{};
			e.originalNormal = m.normal;

			if ( other->type == RnShapeType::Hull )
			{
				RnManifold canonical = m;

				if ( !wheelShape1 )
					Flip( canonical );

				ClassifyHullFeatureFromSATCache( cache, *static_cast<RnHullShape*>(other)->GetHull(), b, canonical, e );
			}

			ModifyContactPlane( b, w.left, m );

			if ( reuse )
			{
				rnProjectFriction( m, manifolds[0] );
				std::copy_n( extra[0].dragImpulses, 2, e.dragImpulses );
				ProjectDragImpulses( manifolds[0], m, e );
			}

			manifolds.assign( 1, m );
			extra.assign( 1, e );
			return;
		}
	}

	manifolds.clear();
	extra.clear();
}

void RnWheelContact::Collide()
{
	if ( !vehicle )
	{
		manifolds.clear();
		extra.clear();
		return;
	}

	RnTransform a = bodies[0]->transform, b = bodies[1]->transform;

	if ( shapes[1]->type == RnShapeType::Mesh )
		CollideWheelMesh( a, b );
	else if ( wheelShape1 )
		CollideWheelConvex( shapes[0], shapes[1], a, b );
	else
		CollideWheelConvex( shapes[1], shapes[0], b, a );
}

static int TriangleFeature( unsigned mask )
{
	// Support masks 001,010,100 are vertices, 011,110,101 are directed edges.
	constexpr int features[] = { 0,1,2,4,3,6,5,7 };
	return features[mask];
}

static int NearestFeature( const RnVector3* p, RnVector3 point )
{
	RnVector3 q = rnClosestPointOnTriangle( p[0], p[1], p[2], point );

	for ( int i = 0; i < 3; ++i )
		if ( (q - p[i]).Length() < 1e-5f )
			return 1+i;

	for ( int i = 0; i < 3; ++i )
		if ( (q - rnClosestPointOnSegment(p[i],p[(i+1)%3],q)).Length() < 1e-5f )
			return 4+i;

	return 7;
}

// Intersect the triangle with the wheel's center plane for an overlapping GJK simplex.
static RnVector3 CenterPlanePoint( const WheelGeometry& w, const RnVector3* p )
{
	RnVector3 hits[3];
	int count = 0;

	for ( int i = 0; i < 3; ++i )
	{
		RnVector3 a = p[i], b = p[(i+2)%3];
		float da = (a - w.pose.position).Dot( w.left ), db = (b - w.pose.position).Dot( w.left );

		if ( da == 0 )
			hits[count++] = a;
		else if ( da*db < 0 )
			hits[count++] = a.Lerp( b, da/(da-db) );
	}

	if ( count == 1 )
		return hits[0];

	if ( count == 2 )
		return rnClosestPointOnSegment( hits[0], hits[1], w.pose.position );

	return rnClosestPointOnTriangle( p[0], p[1], p[2], w.pose.position );
}

void RnWheelContact::CollideWheelMesh( const RnTransform& a, const RnTransform& b )
{
	const RnMeshShape* shape = static_cast<const RnMeshShape*>( shapes[1] );
	const RnBVH* mesh = shape->GetMesh();
	const WheelGeometry w( *vehicle, wheelIndex );
	RnVector3 lo{FLT_MAX,FLT_MAX,FLT_MAX}, hi = -lo;

	for ( int i = 0; i < w.proxy.count; ++i )
	{
		RnVector3 vertex = w.pose.TransformPoint( w.proxy.vertices[i] );
		lo = lo.Min( vertex );
		hi = hi.Max( vertex );
	}

	RnVector3 up = vehicle->GetBodies().GetChassisUp();
	RnVector3 cast = up * (-w.cast);
	RnQuaternion q = b.orientation;
	RnTransform inverse{ b.InverseTransformPoint( {} ), q.Conjugate() };
	RnBounds3 bounds = RnGeometryMath::TransformBounds( {lo.Min( lo + cast ), hi.Max( hi + cast )}, inverse, w.halfThickness );
	RnVector3 skin{RnGeometryMath::HullRadius,RnGeometryMath::HullRadius,RnGeometryMath::HullRadius};
	bounds.mins -= skin;
	bounds.maxs += skin;
	RnArray<int> hits;
	shape->Query( hits, bounds );
	RnArray<RnManifold> next, previous;

	for ( RnManifold* m = manifolds.first; m != manifolds.last; ++m )
		previous.PushBack( *m );

	for ( int* hit = hits.first; hit != hits.last; ++hit )
	{
		RnVector3 p[3];
		shape->GetTriangle( p, b, *hit );
		RnGJKSimplexCache simplex{};
		RnGJKQuery query = rnGJK( w.pose, w.proxy, { {}, {0,0,0,1} }, RnGJKProxy(3,p), simplex, 32 );
		if ( query.distance > w.halfThickness + RnGeometryMath::HullRadius + w.cast )
			continue;

		RnVector3 n, pb;
		int feature;

		if ( query.distance > 100*FLT_EPSILON )
		{
			pb = query.pointB;
			n = (pb - query.pointA).Unit();
			unsigned mask = 0;

			for ( int i = 0; i < simplex.count; ++i )
				mask |= 1u << simplex.indexB[i];

			feature = TriangleFeature( mask );
		}
		else
		{
			pb = CenterPlanePoint( w, p );
			n = (pb - w.pose.position).Unit();

			if ( n.LengthSquared() == 0 )
				n = -up;

			feature = NearestFeature( p, pb - n * RnGeometryMath::LinearSlop );

			if ( (pb - vehicle->GetWheelPosAtMinTravel(wheelIndex)).Dot( n ) < 0 )
				n = -n;
		}

		if ( feature == 7 )
		{
			n = (p[1] - p[0]).Cross( p[2] - p[0] ).Unit();
			RnVector3 origin = query.distance > 100*FLT_EPSILON
				? w.pose.position
				: vehicle->GetWheelPosAtMinTravel(wheelIndex);

			if ( (pb - origin).Dot( n ) <= 0 )
				n = -n;
		}

		RnVector3 pa = w.Support( n );

		if ( feature == 7 )
			pb = pa + n * (pb - pa).Dot( n );

		RnManifold& m = next.emplace_back();
		rnClearManifold( m );
		m.normal = n;
		m.worldPoint = (pa + pb) * 0.5f;
		RnContactGeometry::AddPoint( m, a, pa, b, pb, *hit, ~0u, -1 );
		m.points[0].triangleFeature = static_cast<unsigned char>(feature);
	}

	RnMeshContact::CullInternalContactManifolds( a, b, mesh, next );
	RnArray<Extra> data( next.size() );

	for ( size_t i = 0; i < next.size(); ++i )
	{
		data[i].originalNormal = next[i].normal;
		ModifyContactPlane( b, w.left, next[i] );
	}

	RnArray<int> matches;
	RnMeshContact::MatchManifolds( next, previous, &matches );
	manifolds.Reserve( int(next.size()) );
	manifolds.clear();

	for ( size_t i = 0; i < next.size(); ++i )
	{
		int old = matches[i];

		if ( old >= 0 )
		{
			std::copy_n( extra[old].dragImpulses, 2, data[i].dragImpulses );
			ProjectDragImpulses( previous[old], next[i], data[i] );
		}

		ClassifyTriangleFeature( *mesh, {1,1,1}, b, next[i], data[i] );
		manifolds.PushBack( next[i] );
	}

	std::swap( extra, data );
}
