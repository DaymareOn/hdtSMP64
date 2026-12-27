set(ROOT_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../..")
set(SOURCE_DIR "${ROOT_DIR}/src")

find_package(Bullet CONFIG REQUIRED)
find_package(doctest CONFIG REQUIRED)

add_executable(grip_tests "${CMAKE_CURRENT_SOURCE_DIR}/main.cpp" "${CMAKE_CURRENT_SOURCE_DIR}/test_grip.cpp"
						  "${CMAKE_CURRENT_SOURCE_DIR}/test_sized_struct.cpp" "${SOURCE_DIR}/PluginGripAPI.h"
						  "${SOURCE_DIR}/PluginGripPull.h" "${SOURCE_DIR}/PluginSizedStruct.h")

target_compile_features(grip_tests PRIVATE cxx_std_20)
target_include_directories(grip_tests PRIVATE "${SOURCE_DIR}" ${BULLET_INCLUDE_DIRS})

if("${CMAKE_CXX_COMPILER_ID}" STREQUAL "MSVC")
	target_compile_options(grip_tests PRIVATE "/EHsc" "/permissive-" "/bigobj" "/utf-8")
endif()

target_link_libraries(grip_tests PRIVATE doctest::doctest ${BULLET_LIBRARIES})

add_test(NAME grip_tests COMMAND grip_tests)
