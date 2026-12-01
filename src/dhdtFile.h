#pragma once

// The text format of DynamicHDT's side file, `<save name>.dhdt` in kSaveFolder, which keeps DynamicHDT's state next to
// each saved game (written at kSaveGame, read at kPreLoadGame, main.cpp). Game-independent so the format is tested
// headlessly (tests/validator/test_dhdt_file.cpp); OverrideManager turns the parsed entries into game actions.
//
// Overrides section (the file's start): one header line per actor, `%08X <count>` (form ID in hexadecimal, number of
// overrides), followed by `count` lines `<original physics file>\t<override physics file>`.

#include <cstdint>
#include <format>
#include <istream>
#include <sstream>
#include <string>
#include <string_view>
#include <unordered_map>
#include <vector>

namespace hdt::dhdt
{
	/// Folder of the side files, relative to the game's working directory.
	constexpr std::string_view kSaveFolder = "Data/SKSE/Plugins/hdtOverrideSaves/";
	/// Extension of a side file; the stem is the save's name.
	constexpr std::string_view kFileExtension = ".dhdt";

	/// Per actor form ID, the physics-file overrides: original file → override file. An empty override is a removed
	/// one and is not written.
	using OverrideMap = std::unordered_map<uint32_t, std::unordered_map<std::string, std::string>>;

	/// One override line read back from a side file.
	struct OverrideEntry
	{
		uint32_t actorFormID;
		std::string originalFile;
		std::string overrideFile;

		bool operator==(const OverrideEntry&) const = default;
	};

	/// The overrides section of a side file: for each actor with at least one non-empty override, its header line
	/// then one line per non-empty override. Actors and overrides come in the maps' iteration order.
	inline std::string formatOverrides(const OverrideMap& overrides)
	{
		std::string text;
		for (const auto& [formID, files] : overrides) {
			size_t count = 0;
			for (const auto& [original, overrideFile] : files)
				count += !overrideFile.empty();
			if (count == 0)
				continue;

			text += std::format("{:08X} {}\n", formID, count);
			for (const auto& [original, overrideFile] : files) {
				if (!overrideFile.empty())
					text += original + "\t" + overrideFile + "\n";
			}
		}
		return text;
	}

	/// Reads the overrides section from the start of `in`, in file order. Empty lines between actors are skipped.
	/// Reading stops at the first line that is not an actor header (bad form ID or count), at a missing override line,
	/// or at an override line with no tab; the entries read before that point are returned.
	inline std::vector<OverrideEntry> parseOverrides(std::istream& in)
	{
		std::vector<OverrideEntry> entries;
		std::string line;
		while (std::getline(in, line)) {
			if (line.empty())
				continue;

			std::istringstream header(line);
			uint32_t actorFormID = 0, count = 0;
			header >> std::hex >> actorFormID >> std::dec >> count;
			if (header.fail())
				return entries;

			for (uint32_t i = 0; i < count; ++i) {
				std::string pathLine;
				if (!std::getline(in, pathLine))
					return entries;

				const auto tab = pathLine.find('\t');
				if (tab == std::string::npos)
					return entries;

				entries.push_back({ actorFormID, pathLine.substr(0, tab), pathLine.substr(tab + 1) });
			}
		}
		return entries;
	}
}
