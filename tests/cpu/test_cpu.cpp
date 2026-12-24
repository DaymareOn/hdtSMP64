#include "CpuCheck/CpuReport.h"

#include <doctest/doctest.h>

#include <fstream>
#include <sstream>
#include <string>

using hdt::cpu::Build;
using hdt::cpu::describe;
using hdt::cpu::Feature;
using hdt::cpu::FeatureSet;
using hdt::cpu::has;
using hdt::cpu::Registers;
using hdt::cpu::reportedFeatures;
using hdt::cpu::Support;
using hdt::cpu::testFeatures;

namespace
{
	// What CPUs of these generations report, written as raw numbers so that a wrong bit in the code shows.
	constexpr Registers kPhenomII{ 0x00802009, 0, 0x000037FF, 0 };              // no SSE 4.1
	constexpr Registers kNehalem{ 0x009CE3BD, 0, 0x00000001, 0 };               // SSE 4.2, no AVX
	constexpr Registers kSandyBridge{ 0x1FBAE3BF, 0, 0x00000001, 0x7 };         // AVX
	constexpr Registers kHaswell{ 0x7FFAFBFF, 0x000027AB, 0x00000021, 0x7 };    // AVX2
	constexpr Registers kSkylakeX{ 0x7FFEFBFF, 0xD39FFFFB, 0x00000121, 0xE7 };  // AVX-512

	Registers without(Registers registers, std::uint32_t Registers::* field, int bit)
	{
		registers.*field &= ~(1u << bit);
		return registers;
	}

	/// The best build when every reported instruction set works.
	Build bestBuild(const Registers& registers)
	{
		return hdt::cpu::bestBuild(reportedFeatures(registers));
	}

	bool everythingRuns(Feature) noexcept { return true; }
	bool nothingRuns(Feature) noexcept { return false; }
	bool allButBmi2Runs(Feature feature) noexcept { return feature != Feature::Bmi2; }

	std::string readInstallerConfig()
	{
		std::ifstream file(INSTALLER_CONFIG, std::ios::binary);
		std::stringstream text;
		text << file.rdbuf();
		return text.str();
	}
}

TEST_CASE("each CPU generation gets the most demanding build it can run")
{
	CHECK(bestBuild(kPhenomII) == Build::None);
	CHECK(bestBuild(kNehalem) == Build::NoAvx);
	CHECK(bestBuild(kSandyBridge) == Build::Avx);
	CHECK(bestBuild(kHaswell) == Build::Avx2);
	CHECK(bestBuild(kSkylakeX) == Build::Avx512);
}

TEST_CASE("a CPU that reports nothing runs no build")
{
	CHECK(bestBuild(Registers{}) == Build::None);
}

TEST_CASE("registers that Windows does not save rule out the builds that use them")
{
	auto noAvxState = kSkylakeX;
	noAvxState.xcr0 = 0x3;
	CHECK(bestBuild(noAvxState) == Build::NoAvx);

	auto noAvx512State = kSkylakeX;
	noAvx512State.xcr0 = 0x7;
	CHECK(bestBuild(noAvx512State) == Build::Avx2);

	CHECK(bestBuild(without(kHaswell, &Registers::leaf1Ecx, 27)) == Build::NoAvx);
}

TEST_CASE("one missing instruction set is enough to rule out a build")
{
	CHECK(bestBuild(without(kSkylakeX, &Registers::leaf1Ecx, 19)) == Build::None);   // SSE 4.1
	CHECK(bestBuild(without(kSkylakeX, &Registers::leaf1Ecx, 28)) == Build::NoAvx);  // AVX
	for (int bit : { 12, 29 })                                                       // FMA, F16C
		CHECK(bestBuild(without(kSkylakeX, &Registers::leaf1Ecx, bit)) == Build::Avx);
	for (int bit : { 3, 5, 8 })  // BMI1, AVX2, BMI2
		CHECK(bestBuild(without(kSkylakeX, &Registers::leaf7Ebx, bit)) == Build::Avx);
	CHECK(bestBuild(without(kSkylakeX, &Registers::extendedLeaf1Ecx, 5)) == Build::Avx);  // LZCNT
	for (int bit : { 16, 17, 28, 30, 31 })                                                // AVX-512 F, DQ, CD, BW, VL
		CHECK(bestBuild(without(kSkylakeX, &Registers::leaf7Ebx, bit)) == Build::Avx2);
}

TEST_CASE("the message names options that the installer offers")
{
	const auto config = readInstallerConfig();
	REQUIRE_FALSE(config.empty());

	for (auto build : { Build::NoAvx, Build::Avx, Build::Avx2, Build::Avx512 }) {
		const std::string option = hdt::cpu::installerOption(build);
		CAPTURE(option);
		CHECK_FALSE(option.empty());
		CHECK(config.find("<plugin name=\"" + option + "\">") != std::string::npos);
	}
}

TEST_CASE("a reported instruction set that fails its test rules out the builds that need it")
{
	const auto support = testFeatures(reportedFeatures(kSkylakeX), Build::Avx512, allButBmi2Runs);
	CHECK(has(support.reported, Feature::Bmi2));
	CHECK_FALSE(has(support.working, Feature::Bmi2));
	CHECK(hdt::cpu::bestBuild(support.working) == Build::Avx);
}

TEST_CASE("an instruction set that works without being reported is accepted when the loaded build needs it")
{
	const auto reported = reportedFeatures(kNehalem);
	CHECK(hdt::cpu::bestBuild(testFeatures(reported, Build::Avx, everythingRuns).working) == Build::Avx);
	CHECK(hdt::cpu::bestBuild(testFeatures(reported, Build::Avx, nothingRuns).working) == Build::None);
}

TEST_CASE("an instruction set that is neither reported nor needed is not tested")
{
	const auto support = testFeatures(reportedFeatures(kSandyBridge), Build::NoAvx, everythingRuns);
	CHECK(has(support.tested, Feature::Avx));
	CHECK_FALSE(has(support.tested, Feature::Avx2));
	CHECK_FALSE(has(support.working, Feature::Avx512F));
}

TEST_CASE("on this computer, what is reported runs, and AVX-512 does not run when Windows does not save its registers")
{
	const auto registers = hdt::cpu::readRegisters();
	const auto reported = reportedFeatures(registers);
	const bool avx512RegistersSaved = (registers.xcr0 & 0xE0) == 0xE0;
	for (int i = 0; i < static_cast<int>(Feature::Count); ++i) {
		const auto feature = static_cast<Feature>(i);
		CAPTURE(hdt::cpu::name(feature));
		if (has(reported, feature))
			CHECK(hdt::cpu::runs(feature));
		else if (feature >= Feature::Avx512F && !avx512RegistersSaved)
			CHECK_FALSE(hdt::cpu::runs(feature));
	}
}

TEST_CASE("the log says what works, what is missing and which versions can run")
{
	const auto lines = describe("Some CPU", testFeatures(reportedFeatures(kHaswell), Build::Avx, everythingRuns), Build::Avx);
	REQUIRE(lines.size() == 6);
	CHECK(lines[0] == "CPU: Some CPU");
	CHECK(lines[1] == "SSE4.1: yes. Tested and working: SSE4.1.");
	CHECK(lines[2] == "AVX: yes. Tested and working: AVX.");
	CHECK(lines[3] == "AVX2: yes. Tested and working: AVX2, FMA, F16C, BMI1, BMI2, LZCNT.");
	CHECK(lines[4] == "AVX512: no. Not reported by the CPU or Windows: AVX512F, AVX512DQ, AVX512CD, AVX512BW, AVX512VL.");
	CHECK(lines[5] == "Version of FSMP loaded: AVX (recommended). Versions this computer can run: No AVX, AVX (recommended), AVX2.");
}

TEST_CASE("the log shows a difference between what is reported and what works")
{
	const auto failing = describe("", testFeatures(reportedFeatures(kHaswell), Build::Avx, allButBmi2Runs), Build::Avx);
	CHECK(failing[3] == "AVX2: no. Tested and working: AVX2, FMA, F16C, BMI1, LZCNT. Reported, but the test failed: BMI2.");

	const auto hidden = describe("", testFeatures(reportedFeatures(kNehalem), Build::Avx, everythingRuns), Build::Avx);
	CHECK(hidden[2] == "AVX: yes. Working, although the CPU or Windows doesn't report it: AVX.");
}
