#pragma once

#include <cstdint>

// Compiled without /arch, unlike the rest of the plugin: do not include this header from a file built for AVX, and use
// no STL here. The linker keeps one copy of an inline function, and that copy could be the AVX one.
namespace hdt::cpu
{
	/// The builds of FSMP, each needing more of the CPU than the previous one. None: no build runs on this CPU.
	enum class Build
	{
		None,
		NoAvx,
		Avx,
		Avx2,
		Avx512
	};

	/// What the CPU and Windows report. A field the CPU cannot report stays 0, which reads as "not supported".
	struct Registers
	{
		std::uint32_t leaf1Ecx = 0;
		std::uint32_t leaf7Ebx = 0;
		std::uint32_t extendedLeaf1Ecx = 0;
		std::uint64_t xcr0 = 0;  // the register states Windows saves when it switches threads
	};

	[[nodiscard]] Registers readRegisters() noexcept;

	/// The most demanding build this CPU and Windows can run. Each build needs everything the previous one needs, plus
	/// every instruction set the compiler may use for its /arch option. An AVX build also needs Windows to save the
	/// AVX registers: without that, its instructions fail even on a CPU that has them.
	[[nodiscard]] Build bestBuild(const Registers& registers) noexcept;

	/// The name of the build's option in the installer (fomod tree/fomod/ModuleConfig.xml).
	[[nodiscard]] const char* installerOption(Build build) noexcept;
}
