#pragma once

#include <cstdint>

// The code behind this header is compiled without /arch, unlike the rest of the plugin, because it runs before we know
// what the CPU can do. Keep this header free of STL, inline and constexpr functions: the linker keeps one copy of such
// a function, and that copy could be the one built for AVX.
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

	/// The instruction sets the compiler may use in at least one build. AVX-512 is a family: a CPU can have some of its
	/// parts without the others.
	enum class Feature
	{
		Sse41,
		Avx,
		Avx2,
		Fma,
		F16c,
		Bmi1,
		Bmi2,
		Lzcnt,
		Avx512F,
		Avx512Dq,
		Avx512Cd,
		Avx512Bw,
		Avx512Vl,
		Count
	};

	/// A set of Feature values: bit N stands for the value N.
	using FeatureSet = std::uint32_t;

	/// What the CPU and Windows report. A field the CPU cannot report is 0, which reads as "not supported".
	struct Registers
	{
		std::uint32_t leaf1Ecx;
		std::uint32_t leaf7Ebx;
		std::uint32_t extendedLeaf1Ecx;
		std::uint64_t xcr0;  // the register states Windows saves when it switches threads
	};

	struct Support
	{
		FeatureSet reported;  // the CPU has it and Windows allows it, according to them
		FeatureSet tested;    // we ran an instruction of it
		FeatureSet working;   // that instruction ran and gave the right result
	};

	constexpr int kNameSize = 49;

	/// Writes the name of the CPU, or an empty string when the CPU does not give it.
	void readName(char (&name)[kNameSize]) noexcept;

	[[nodiscard]] Registers readRegisters() noexcept;
	[[nodiscard]] FeatureSet reportedFeatures(const Registers& registers) noexcept;

	/// Runs an instruction of this set on constant data. False when the CPU refuses it or gives a wrong result.
	[[nodiscard]] bool runs(Feature feature) noexcept;

	/// Tests each instruction set that is reported, to catch one that is reported and fails, and each one that `loaded`
	/// needs, to accept one that works without being reported (an emulator can do this). The others are not
	/// tested: an instruction the CPU lacks raises an exception, which a crash logger can note even when we handle it.
	[[nodiscard]] Support testFeatures(FeatureSet reported, Build loaded, bool (*run)(Feature) noexcept) noexcept;

	/// Everything a build needs, including what the less demanding builds need.
	[[nodiscard]] FeatureSet neededBy(Build build) noexcept;

	/// The most demanding build that runs with these instruction sets.
	[[nodiscard]] Build bestBuild(FeatureSet working) noexcept;

	[[nodiscard]] bool has(FeatureSet set, Feature feature) noexcept;
	[[nodiscard]] const char* name(Feature feature) noexcept;

	/// The name of the build's option in the installer (fomod tree/fomod/ModuleConfig.xml).
	[[nodiscard]] const char* installerOption(Build build) noexcept;

	/// The build of this DLL, and what the check at load found on this computer (LoadGuard.cpp).
	[[nodiscard]] Build loadedBuild() noexcept;
	[[nodiscard]] const Support& supportAtLoad() noexcept;
}
