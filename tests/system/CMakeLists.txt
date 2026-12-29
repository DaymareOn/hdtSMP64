set(ROOT_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../..")
set(SOURCE_DIR "${ROOT_DIR}/src")

find_package(Bullet CONFIG REQUIRED)
find_package(doctest CONFIG REQUIRED)

add_executable(
	system_tests
	"${CMAKE_CURRENT_SOURCE_DIR}/main.cpp"
	"${CMAKE_CURRENT_SOURCE_DIR}/test_force_field.cpp"
	"${CMAKE_CURRENT_SOURCE_DIR}/test_hang.cpp"
	"${CMAKE_CURRENT_SOURCE_DIR}/test_length_limit.cpp"
	"${CMAKE_CURRENT_SOURCE_DIR}/test_pinned_body.cpp"
	"${CMAKE_CURRENT_SOURCE_DIR}/test_segment_push.cpp"
	"${SOURCE_DIR}/hdtSkinnedMesh/hdtHang.h"
	"${SOURCE_DIR}/hdtSkinnedMesh/hdtLengthLimit.h"
	"${SOURCE_DIR}/hdtSkinnedMesh/hdtSegmentPush.h"
	"${SOURCE_DIR}/PluginForceField.h"
	"${SOURCE_DIR}/PluginPinnedBody.h"
	"${SOURCE_DIR}/PluginVector.h")

target_compile_features(system_tests PRIVATE cxx_std_20)
target_include_directories(system_tests PRIVATE "${SOURCE_DIR}" ${BULLET_INCLUDE_DIRS})

if("${CMAKE_CXX_COMPILER_ID}" STREQUAL "MSVC")
	target_compile_options(system_tests PRIVATE "/EHsc" "/permissive-" "/bigobj" "/utf-8")
endif()

target_link_libraries(system_tests PRIVATE doctest::doctest ${BULLET_LIBRARIES})

add_test(NAME system_tests COMMAND system_tests)
