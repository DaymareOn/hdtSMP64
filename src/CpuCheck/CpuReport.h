#pragma once

#include "CpuFeatures.h"

#include <string>
#include <string_view>
#include <vector>

namespace hdt::cpu
{
	/// The lines for the log: the CPU, then for each family of instruction sets whether it works and which of its parts
	/// are missing, then the version of FSMP that is loaded and the ones this computer can run. A part is missing when it
	/// is not reported, or when it is reported and its test failed.
	[[nodiscard]] std::vector<std::string> describe(std::string_view cpuName, const Support& support, Build loaded);
}
