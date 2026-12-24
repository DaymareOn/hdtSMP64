#include "CpuCheck/CpuFeatures.h"

#include <doctest/doctest.h>

#include <fstream>
#include <sstream>
#include <string>

using hdt::cpu::bestBuild;
using hdt::cpu::Build;
using hdt::cpu::Registers;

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
