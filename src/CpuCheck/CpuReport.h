#pragma once

#include "CpuFeatures.h"

#include <string>
#include <string_view>
#include <vector>

namespace hdt::cpu
{
	/// The lines for the log: the CPU, then for each version of FSMP whether this computer can run it, the instruction
	/// sets it needs and the ones that are missing, then the version that is loaded. An instruction set is missing when it
	/// is not reported, or when it is reported and its test failed.
	[[nodiscard]] std::vector<std::string> describe(std::string_view cpuName, const Support& support, Build loaded);
}
