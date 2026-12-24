# cpu_tests - doctest unit suite for the CPU check and its report in the log (src/CpuCheck). Built only when
# BUILD_CPU_TESTS is ON (a dev/CI tool, never packaged).

set(ROOT_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../..")

find_package(doctest CONFIG REQUIRED)

add_executable(cpu_tests "${CMAKE_CURRENT_SOURCE_DIR}/main.cpp" "${CMAKE_CURRENT_SOURCE_DIR}/test_cpu.cpp"
						 "${ROOT_DIR}/src/CpuCheck/CpuFeatures.cpp" "${ROOT_DIR}/src/CpuCheck/CpuFeatures.h"
						 "${ROOT_DIR}/src/CpuCheck/CpuProbes.cpp" "${ROOT_DIR}/src/CpuCheck/CpuReport.cpp"
						 "${ROOT_DIR}/src/CpuCheck/CpuReport.h")

target_compile_features(cpu_tests PRIVATE cxx_std_20)
target_include_directories(cpu_tests PRIVATE "${ROOT_DIR}/src")
target_compile_definitions(cpu_tests PRIVATE "INSTALLER_CONFIG=\"${ROOT_DIR}/fomod tree/fomod/ModuleConfig.xml\"")

if("${CMAKE_CXX_COMPILER_ID}" STREQUAL "MSVC")
	target_compile_options(cpu_tests PRIVATE "/EHsc" "/permissive-" "/bigobj" "/utf-8")
endif()

target_link_libraries(cpu_tests PRIVATE doctest::doctest)

add_test(NAME cpu_tests COMMAND cpu_tests)

# Loads a build of the plugin without the game. It is run by hand: load_dll.cpp explains its output.
add_executable(load_dll "${CMAKE_CURRENT_SOURCE_DIR}/load_dll.cpp")
