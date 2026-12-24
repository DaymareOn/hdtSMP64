#include "CpuFeatures.h"

#include <intrin.h>

namespace hdt::cpu
{
	namespace
	{
		// CPUID leaf 1, ECX
		constexpr std::uint32_t kFma = 1u << 12;
		constexpr std::uint32_t kSse41 = 1u << 19;
		constexpr std::uint32_t kOsXsave = 1u << 27;
		constexpr std::uint32_t kAvx = 1u << 28;
		constexpr std::uint32_t kF16c = 1u << 29;

		// CPUID leaf 7, EBX
		constexpr std::uint32_t kBmi1 = 1u << 3;
		constexpr std::uint32_t kAvx2 = 1u << 5;
		constexpr std::uint32_t kBmi2 = 1u << 8;
		constexpr std::uint32_t kAvx512F = 1u << 16;
		constexpr std::uint32_t kAvx512Dq = 1u << 17;
		constexpr std::uint32_t kAvx512Cd = 1u << 28;
		constexpr std::uint32_t kAvx512Bw = 1u << 30;
		constexpr std::uint32_t kAvx512Vl = 1u << 31;

		// CPUID leaf 0x80000001, ECX
		constexpr std::uint32_t kLzcnt = 1u << 5;

		// XCR0
		constexpr std::uint64_t kAvxState = 0x6;      // XMM and YMM
		constexpr std::uint64_t kAvx512State = 0xE6;  // the same, plus the mask and ZMM registers

		constexpr bool hasAll(std::uint64_t value, std::uint64_t bits) noexcept
		{
			return (value & bits) == bits;
		}
	}

	Registers readRegisters() noexcept
	{
		Registers registers;
		int regs[4]{};

		__cpuid(regs, 0);
		const int maxLeaf = regs[0];

		__cpuid(regs, 1);
		registers.leaf1Ecx = static_cast<std::uint32_t>(regs[2]);

		if (maxLeaf >= 7) {
			__cpuidex(regs, 7, 0);
			registers.leaf7Ebx = static_cast<std::uint32_t>(regs[1]);
		}

		__cpuid(regs, static_cast<int>(0x80000000u));
		if (static_cast<std::uint32_t>(regs[0]) >= 0x80000001u) {
			__cpuid(regs, static_cast<int>(0x80000001u));
			registers.extendedLeaf1Ecx = static_cast<std::uint32_t>(regs[2]);
		}

		// XGETBV is itself an illegal instruction when Windows has not enabled it.
		if (hasAll(registers.leaf1Ecx, kOsXsave))
			registers.xcr0 = _xgetbv(0);

		return registers;
	}

	Build bestBuild(const Registers& registers) noexcept
	{
		if (!hasAll(registers.leaf1Ecx, kSse41))
			return Build::None;

		if (!hasAll(registers.leaf1Ecx, kOsXsave | kAvx) || !hasAll(registers.xcr0, kAvxState))
			return Build::NoAvx;

		if (!hasAll(registers.leaf1Ecx, kFma | kF16c) || !hasAll(registers.leaf7Ebx, kAvx2 | kBmi1 | kBmi2) ||
			!hasAll(registers.extendedLeaf1Ecx, kLzcnt))
			return Build::Avx;

		if (!hasAll(registers.leaf7Ebx, kAvx512F | kAvx512Dq | kAvx512Cd | kAvx512Bw | kAvx512Vl) ||
			!hasAll(registers.xcr0, kAvx512State))
			return Build::Avx2;

		return Build::Avx512;
	}

	const char* installerOption(Build build) noexcept
	{
		switch (build) {
		case Build::NoAvx:
			return "No AVX";
		case Build::Avx:
			return "AVX (recommended)";
		case Build::Avx2:
			return "AVX2";
		case Build::Avx512:
			return "AVX512";
		case Build::None:
			break;
		}
		return "";
	}
}
