//
// This is free and unencumbered software released into the public domain.
// See LICENSE.md for the full text.
//
// SPDX-License-Identifier: Unlicense
//

#include "vrn_collision.h"
#include "rubikon/serialize.h"

class CCollisionQuery final : public ICollisionQuery
{
public:
	explicit CCollisionQuery( CPhysCollide* collide );
	~CCollisionQuery() override;

	int				ConvexCount() override;
	int				TriangleCount( int convexIndex ) override;
	unsigned int	GetGameData( int convexIndex ) override;
	void			GetTriangleVerts( int convexIndex, int triangleIndex, Vector* verts ) override;
	void			SetTriangleVerts( int convexIndex, int triangleIndex, const Vector* verts ) override;
	int				GetTriangleMaterialIndex( int convexIndex, int triangleIndex ) override;
	void			SetTriangleMaterialIndex( int convexIndex, int triangleIndex, int index7bits ) override;

private:
	CPhysCollide* m_collide; // Borrowed from CreateQueryModel's caller.
};

CCollisionQuery::CCollisionQuery( CPhysCollide* collide )
	: m_collide( collide )
{
}

CCollisionQuery::~CCollisionQuery() = default;

int CCollisionQuery::ConvexCount()
{
	return static_cast<int>( m_collide->hulls.size() );
}

unsigned int CCollisionQuery::GetGameData( int convexIndex )
{
	const std::size_t index = static_cast<std::size_t>( convexIndex );
	if ( index >= m_collide->hulls.size() )
		return 0;

	return static_cast<unsigned int>( m_collide->hulls[index]->gameData );
}

// This implementation exposes no triangles and leaves output buffers untouched.
int CCollisionQuery::TriangleCount( int )
{
	return 0;
}

void CCollisionQuery::GetTriangleVerts( int, int, Vector* )
{
}

void CCollisionQuery::SetTriangleVerts( int, int, const Vector* )
{
}

int CCollisionQuery::GetTriangleMaterialIndex( int, int )
{
	return 0;
}

void CCollisionQuery::SetTriangleMaterialIndex( int, int, int )
{
}

ICollisionQuery* CPhysicsCollision::CreateQueryModel( CPhysCollide* pCollide )
{
	return new CCollisionQuery( pCollide );
}

void CPhysicsCollision::DestroyQueryModel( ICollisionQuery* pQuery )
{
	delete pQuery;
}
