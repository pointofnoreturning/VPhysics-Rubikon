# Compiled straight into vphysics_rubikon, which defines the convars the contact solver reads
set( rubikon_units rncommon body shape contact world joint island broadphase dynamictree event
	convexcontact meshcontact sphereshape capsuleshape hullshape meshshape bvh
	collide clipping sat manifold geometry hull mass toi gjk gjkfeatures simplex
	distancejoint prismaticjoint pulley revolutejoint rigidjoint sphericaljoint
	wheelcontact wheeljoint vehicle vehiclebodies vehicletires vehiclesteering vehiclestabilizer
	vehiclesuspension vehicledrivetrain vehicleaero vehicleartificialforces )
set( rubikon_sources
	"${CMAKE_CURRENT_LIST_DIR}/../quickhull/qhConvex.cpp"
	"${CMAKE_CURRENT_LIST_DIR}/../quickhull/qhHalfEdge.cpp" )
foreach( unit IN LISTS rubikon_units )
	list( APPEND rubikon_sources "${CMAKE_CURRENT_LIST_DIR}/${unit}.cpp" )
endforeach()

set( RUBIKON_TASKFLOW_DIR "${CMAKE_CURRENT_LIST_DIR}/externals/taskflow" )
if( NOT EXISTS "${RUBIKON_TASKFLOW_DIR}/taskflow/taskflow.hpp" )
	message( FATAL_ERROR "Initialize src/thirdparty/rubikon/externals/taskflow with git submodule update --init from the parent repository." )
endif()

find_package( Threads REQUIRED )
add_library( rubikon_taskflow INTERFACE )
target_compile_features( rubikon_taskflow INTERFACE cxx_std_20 )
target_include_directories( rubikon_taskflow SYSTEM INTERFACE "${RUBIKON_TASKFLOW_DIR}" )
target_link_libraries( rubikon_taskflow INTERFACE Threads::Threads )
