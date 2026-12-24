#include "CpuReport.h"

namespace hdt::cpu
{
	namespace
	{
		struct Family
		{
			const char* name;
			Build firstBuild;
			Build previousBuild;
		};

		constexpr Family kFamilies[] = {
			{ "SSE4.1", Build::NoAvx, Build::None },
			{ "AVX", Build::Avx, Build::NoAvx },
			{ "AVX2", Build::Avx2, Build::Avx },
			{ "AVX512", Build::Avx512, Build::Avx2 },
		};

		std::string names(FeatureSet set)
		{
			std::string list;
			for (int i = 0; i < static_cast<int>(Feature::Count); ++i) {
				const auto feature = static_cast<Feature>(i);
				if (!has(set, feature))
					continue;
				if (!list.empty())
					list += ", ";
				list += name(feature);
			}
			return list;
		}

		std::string describeFamily(const Family& family, const Support& support)
		{
			const auto parts = neededBy(family.firstBuild) & ~neededBy(family.previousBuild);
			const auto working = parts & support.working;

			std::string line = std::string(family.name) + (working == parts ? ": yes." : ": no.");
			const auto add = [&line](const char* title, FeatureSet set) {
				if (set != 0)
					line += std::string(" ") + title + ": " + names(set) + ".";
			};
			add("Tested and working", working & support.reported);
			add("Working, although the CPU or Windows doesn't report it", working & ~support.reported);
			add("Reported, but the test failed", parts & support.reported & ~support.working);
			add("Not reported by the CPU or Windows", parts & ~support.reported & ~support.working);
			return line;
		}
	}

	std::vector<std::string> describe(std::string_view cpuName, const Support& support, Build loaded)
	{
		std::vector<std::string> lines{ "CPU: " + std::string(cpuName) };
		for (const auto& family : kFamilies)
			lines.push_back(describeFamily(family, support));

		std::string usable;
		for (const auto& family : kFamilies) {
			if (family.firstBuild > bestBuild(support.working))
				break;
			if (!usable.empty())
				usable += ", ";
			usable += installerOption(family.firstBuild);
		}
		lines.push_back(std::string("Version of FSMP loaded: ") + installerOption(loaded) + ". Versions this computer can run: " + usable + ".");
		return lines;
	}
}
