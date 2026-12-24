# The check that refuses to load the plugin on a CPU that lacks the instructions of this build. It runs before the rest
# of the plugin, so its own code must run on any CPU: this folder drops the /arch option every other file is built with,
# and takes from that option the build to check for.
string(REGEX MATCH "/arch:([^ ]+)" _arch_option "${CMAKE_CXX_FLAGS}")
if("${_arch_option}" STREQUAL "")
	set(_build "NoAvx")
elseif("${CMAKE_MATCH_1}" STREQUAL "AVX")
	set(_build "Avx")
elseif("${CMAKE_MATCH_1}" STREQUAL "AVX2")
	set(_build "Avx2")
elseif("${CMAKE_MATCH_1}" STREQUAL "AVX512")
	set(_build "Avx512")
else()
	message(FATAL_ERROR "CpuCheck does not know which CPU features ${_arch_option} needs. Add it to CpuFeatures.cpp.")
endif()
string(REGEX REPLACE "/arch:[^ ]+" "" CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS}")

add_library(cpu_check OBJECT CpuFeatures.h CpuFeatures.cpp CpuProbes.cpp LoadGuard.cpp)
target_compile_features(cpu_check PRIVATE cxx_std_20)
target_compile_definitions(cpu_check PRIVATE "FSMP_BUILD=${_build}" WIN32_LEAN_AND_MEAN)

if("${CMAKE_CXX_COMPILER_ID}" STREQUAL "MSVC")
	target_compile_options(
		cpu_check
		PRIVATE "/sdl"
				"/utf-8"
				"/Zi"
				"/permissive-"
				"/W4"
				"/WX"
				"/external:anglebrackets"
				"/external:W0")
endif()
