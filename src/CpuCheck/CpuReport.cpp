#include "CpuReport.h"

namespace hdt::cpu
{
	namespace
	{
		constexpr Build kBuilds[] = { Build::NoAvx, Build::Avx, Build::Avx2, Build::Avx512 };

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

		/// Lists what is missing from everything the build needs, so a build whose own instruction sets work still shows
		/// what it lacks from the less demanding ones.
		std::string describeBuild(Build build, FeatureSet ownNeeds, const Support& support)
		{
			const auto needed = neededBy(build);
			const bool runs = build <= bestBuild(support.working);

			std::string line = std::string("FSMP \"") + installerOption(build) + "\": this computer " + (runs ? "can" : "can't") + " run it.";
			const auto add = [&line](const char* title, FeatureSet set) {
				if (set != 0)
					line += std::string(" ") + title + ": " + names(set) + ".";
			};
			add(build == Build::NoAvx ? "It needs" : "It also needs", ownNeeds);
			add("Missing, because the CPU or Windows doesn't report it", needed & ~support.reported & ~support.working);
			add("Missing, because it is reported but its test failed", needed & support.reported & ~support.working);
			add("Working, although the CPU or Windows doesn't report it", ownNeeds & support.working & ~support.reported);
			return line;
		}
	}

	std::vector<std::string> describe(std::string_view cpuName, const Support& support, Build loaded)
	{
		std::vector<std::string> lines{ "CPU: " + std::string(cpuName) };
		FeatureSet alreadyListed = 0;
		for (const auto build : kBuilds) {
			lines.push_back(describeBuild(build, neededBy(build) & ~alreadyListed, support));
			alreadyListed = neededBy(build);
		}
		lines.push_back(std::string("FSMP version loaded: \"") + installerOption(loaded) + "\".");
		return lines;
	}
}
