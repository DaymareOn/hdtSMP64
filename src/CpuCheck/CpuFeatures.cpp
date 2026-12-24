#include "CpuFeatures.h"

#include <intrin.h>

namespace hdt::cpu
{
	namespace
	{
		constexpr int kFeatureCount = static_cast<int>(Feature::Count);

		constexpr FeatureSet bit(Feature feature) noexcept
		{
			return 1u << static_cast<int>(feature);
		}

		/// Where the CPU reports a feature, and the first build that needs it.
		struct FeatureInfo
		{
			Feature feature;
			const char* name;
			std::uint32_t Registers::* field;
			int reportBit;
			Build firstBuild;
		};

		constexpr FeatureInfo kFeatures[] = {
			{ Feature::Sse41, "SSE4.1", &Registers::leaf1Ecx, 19, Build::NoAvx },
			{ Feature::Avx, "AVX", &Registers::leaf1Ecx, 28, Build::Avx },
			{ Feature::Avx2, "AVX2", &Registers::leaf7Ebx, 5, Build::Avx2 },
			{ Feature::Fma, "FMA", &Registers::leaf1Ecx, 12, Build::Avx2 },
			{ Feature::F16c, "F16C", &Registers::leaf1Ecx, 29, Build::Avx2 },
			{ Feature::Bmi1, "BMI1", &Registers::leaf7Ebx, 3, Build::Avx2 },
			{ Feature::Bmi2, "BMI2", &Registers::leaf7Ebx, 8, Build::Avx2 },
			{ Feature::Lzcnt, "LZCNT", &Registers::extendedLeaf1Ecx, 5, Build::Avx2 },
			{ Feature::Avx512F, "AVX512F", &Registers::leaf7Ebx, 16, Build::Avx512 },
			{ Feature::Avx512Dq, "AVX512DQ", &Registers::leaf7Ebx, 17, Build::Avx512 },
			{ Feature::Avx512Cd, "AVX512CD", &Registers::leaf7Ebx, 28, Build::Avx512 },
			{ Feature::Avx512Bw, "AVX512BW", &Registers::leaf7Ebx, 30, Build::Avx512 },
			{ Feature::Avx512Vl, "AVX512VL", &Registers::leaf7Ebx, 31, Build::Avx512 },
		};
		static_assert(sizeof(kFeatures) / sizeof(kFeatures[0]) == kFeatureCount);

		constexpr Build kBuildsFromMostDemanding[] = { Build::Avx512, Build::Avx2, Build::Avx, Build::NoAvx };

		constexpr int kOsXsaveBit = 27;  // CPUID leaf 1, ECX

		// XCR0
		constexpr std::uint64_t kAvxState = 0x6;      // XMM and YMM
		constexpr std::uint64_t kAvx512State = 0xE6;  // the same, plus the mask and ZMM registers

		constexpr FeatureSet kAvxRegisterFeatures = bit(Feature::Avx) | bit(Feature::Avx2) | bit(Feature::Fma) | bit(Feature::F16c);
		constexpr FeatureSet kAvx512Features = bit(Feature::Avx512F) | bit(Feature::Avx512Dq) | bit(Feature::Avx512Cd) |
		                                       bit(Feature::Avx512Bw) | bit(Feature::Avx512Vl);

		constexpr bool hasAll(std::uint64_t value, std::uint64_t bits) noexcept
		{
			return (value & bits) == bits;
		}
	}

	Registers readRegisters() noexcept
	{
		Registers registers{};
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
		if (hasAll(registers.leaf1Ecx, 1u << kOsXsaveBit))
			registers.xcr0 = _xgetbv(0);

		return registers;
	}

	void readName(char (&name)[kNameSize]) noexcept
	{
		name[0] = '\0';
		int regs[4]{};
		__cpuid(regs, static_cast<int>(0x80000000u));
		if (static_cast<std::uint32_t>(regs[0]) < 0x80000004u)
			return;

		for (int part = 0; part < 3; ++part) {
			__cpuid(regs, static_cast<int>(0x80000002u) + part);
			__movsb(reinterpret_cast<unsigned char*>(name) + part * sizeof(regs), reinterpret_cast<const unsigned char*>(regs), sizeof(regs));
		}
		name[kNameSize - 1] = '\0';
	}

	/// Reads the bit of each feature, then drops the ones whose registers Windows does not save: their instructions fail
	/// even on a CPU that has them.
	FeatureSet reportedFeatures(const Registers& registers) noexcept
	{
		FeatureSet reported = 0;
		for (const auto& info : kFeatures)
			if ((registers.*info.field >> info.reportBit) & 1u)
				reported |= bit(info.feature);

		const std::uint64_t savedStates = hasAll(registers.leaf1Ecx, 1u << kOsXsaveBit) ? registers.xcr0 : 0;
		if (!hasAll(savedStates, kAvxState))
			reported &= ~kAvxRegisterFeatures;
		if (!hasAll(savedStates, kAvx512State))
			reported &= ~kAvx512Features;
		return reported;
	}

	Support testFeatures(FeatureSet reported, Build loaded, bool (*run)(Feature) noexcept) noexcept
	{
		Support support{ reported, reported | neededBy(loaded), 0 };
		for (const auto& info : kFeatures)
			if (has(support.tested, info.feature) && run(info.feature))
				support.working |= bit(info.feature);
		return support;
	}

	FeatureSet neededBy(Build build) noexcept
	{
		FeatureSet needed = 0;
		for (const auto& info : kFeatures)
			if (info.firstBuild <= build)
				needed |= bit(info.feature);
		return needed;
	}

	Build bestBuild(FeatureSet working) noexcept
	{
		for (auto build : kBuildsFromMostDemanding)
			if (hasAll(working, neededBy(build)))
				return build;
		return Build::None;
	}

	bool has(FeatureSet set, Feature feature) noexcept
	{
		return hasAll(set, bit(feature));
	}

	const char* name(Feature feature) noexcept
	{
		for (const auto& info : kFeatures)
			if (info.feature == feature)
				return info.name;
		return "";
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
