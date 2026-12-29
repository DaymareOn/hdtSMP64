set(ROOT_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../..")
set(SOURCE_DIR "${ROOT_DIR}/src")

find_package(Bullet CONFIG REQUIRED)
find_package(doctest CONFIG REQUIRED)

add_executable(
	mesh_tests
	"${CMAKE_CURRENT_SOURCE_DIR}/main.cpp" "${CMAKE_CURRENT_SOURCE_DIR}/test_mesh_fray.cpp"
	"${CMAKE_CURRENT_SOURCE_DIR}/test_mesh_pieces.cpp" "${SOURCE_DIR}/PluginMeshFray.h"
	"${SOURCE_DIR}/PluginMeshPieces.h" "${SOURCE_DIR}/PluginVector.h")

target_compile_features(mesh_tests PRIVATE cxx_std_20)
target_include_directories(mesh_tests PRIVATE "${SOURCE_DIR}" ${BULLET_INCLUDE_DIRS})

if("${CMAKE_CXX_COMPILER_ID}" STREQUAL "MSVC")
	target_compile_options(mesh_tests PRIVATE "/EHsc" "/permissive-" "/bigobj" "/utf-8")
endif()

target_link_libraries(mesh_tests PRIVATE doctest::doctest ${BULLET_LIBRARIES})

add_test(NAME mesh_tests COMMAND mesh_tests)
