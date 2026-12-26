set(ROOT_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../..")
set(SOURCE_DIR "${ROOT_DIR}/src")

find_package(doctest CONFIG REQUIRED)

add_executable(mesh_tests "${CMAKE_CURRENT_SOURCE_DIR}/main.cpp" "${CMAKE_CURRENT_SOURCE_DIR}/test_mesh_pieces.cpp"
						  "${SOURCE_DIR}/PluginMeshPieces.h")

target_compile_features(mesh_tests PRIVATE cxx_std_20)
target_include_directories(mesh_tests PRIVATE "${SOURCE_DIR}")

if("${CMAKE_CXX_COMPILER_ID}" STREQUAL "MSVC")
	target_compile_options(mesh_tests PRIVATE "/EHsc" "/permissive-" "/bigobj" "/utf-8")
endif()

target_link_libraries(mesh_tests PRIVATE doctest::doctest)

add_test(NAME mesh_tests COMMAND mesh_tests)
