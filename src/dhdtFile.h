#pragma once

// DynamicHDT's side file, `<save name>.dhdt` in kSaveFolder, which keeps DynamicHDT's state next to each saved game
// (written at kSaveGame, read at kPreLoadGame, main.cpp): its name, its text format and how it is saved.
// Game-independent so all of it is tested headlessly (tests/validator/test_dhdt_file.cpp); OverrideManager turns the
// parsed entries into game actions.
//
// Overrides section (the file's start): one header line per actor, `%08X <count>` (form ID in hexadecimal, number of
// overrides), followed by `count` lines `<original physics file>\t<override physics file>`.

#include "hdtStringUtils.h"

#include <windows.h>

// shlwapi.h uses types windows.h declares, so it stays in its own include block after it: clang-format sorts each
// block alphabetically.
#include <shlwapi.h>

#include <cstdint>
#include <cstring>
#include <filesystem>
#include <format>
#include <fstream>
#include <istream>
#include <optional>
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
	/// Extension added to a side file's name while it is being written, before it replaces the side file.
	constexpr std::string_view kTemporaryExtension = ".tmp";
	/// Extension of a saved game, which SKSE appends to the save's name at kPreLoadGame and not at kSaveGame.
	constexpr std::string_view kSaveGameExtension = ".ess";
	/// An absolute folder that isPlainFileName joins a name to, so that Windows judges the name alone, whatever the
	/// game's working directory is. Nothing is read or written there.
	constexpr std::string_view kNameProbeFolder = "C:\\dhdt-name-probe\\";

	/// True when Windows opens `name` as that one file inside a folder. Windows itself decides, through two of its
	/// documented functions:
	/// - every character must be one the shell accepts in a long file name, and not a path separator or a wildcard
	///   (PathGetCharTypeA): this refuses \ / : * ? " < > | and control characters. A double-byte character of the
	///   ANSI code page is skipped whole, since its second byte can equal one of those characters;
	/// - the path of `name` inside kNameProbeFolder must come back unchanged from Windows' own path normalization
	///   (GetFullPathNameA): this refuses "." and "..", a name Windows would cut its trailing dots or spaces from, and
	///   a name the running Windows opens as a device (CON, COM1… on the versions that still reserve them inside a
	///   folder).
	/// A name too long for one path (MAX_PATH) is refused too.
	inline bool isPlainFileName(std::string_view name)
	{
		if (name.empty())
			return false;
		for (size_t i = 0; i < name.size(); ++i) {
			const auto c = static_cast<unsigned char>(name[i]);
			if (IsDBCSLeadByte(c)) {
				if (++i == name.size())
					return false;
				continue;
			}

			const UINT type = PathGetCharTypeA(c);
			if (!(type & GCT_LFNCHAR) || (type & (GCT_SEPARATOR | GCT_WILD)))
				return false;
		}

		const std::string probe = std::string(kNameProbeFolder) + std::string(name);
		char full[MAX_PATH];
		const DWORD length = GetFullPathNameA(probe.c_str(), MAX_PATH, full, nullptr);
		return length == probe.size() && probe == full;
	}

	/// The side file's name for the save SKSE names in a kSaveGame message, or in a kPreLoadGame message when `atLoad`
	/// (`data`, `dataLen` bytes; a `dataLen` of 0 means the name ends at its NUL): the text before the first NUL
	/// within those bytes, at load without its trailing kSaveGameExtension (any case), followed by kFileExtension. So a
	/// save gets the same side file when it is saved and when it is loaded, even a save whose own name ends in ".ess".
	/// Nothing is returned when the stem is empty, "." or "..", or when the result is not a plain file name
	/// (isPlainFileName): the name comes from the game and is joined to a folder path, so such a save gets no side
	/// file rather than one elsewhere.
	inline std::optional<std::string> sideFileName(const char* data, uint32_t dataLen, bool atLoad)
	{
		if (!data)
			return std::nullopt;

		std::string stem(data, dataLen ? strnlen(data, dataLen) : strlen(data));
		if (atLoad && stem.size() >= kSaveGameExtension.size() &&
			ToLowerAscii(stem.substr(stem.size() - kSaveGameExtension.size())) == kSaveGameExtension)
			stem.resize(stem.size() - kSaveGameExtension.size());

		if (stem.empty() || stem == "." || stem == "..")
			return std::nullopt;

		std::string fileName = stem + std::string(kFileExtension);
		if (!isPlainFileName(fileName))
			return std::nullopt;
		return fileName;
	}

	/// The outcome of saveSideFile, which the save handler logs.
	enum class SideFileWrite
	{
		Written,    ///< The state was written to the side file.
		Removed,    ///< The state was empty, and an older side file of that name was deleted.
		Untouched,  ///< The state was empty, and there was no side file of that name to delete.
		Failed      ///< The side file could not be written or deleted; `error` says why.
	};

	/// Saves DynamicHDT's state `text` in the side file `fileName` inside `folder`, when the game saves.
	/// - Empty state: deletes the side file of that name, if there is one. Quicksaves and autosaves reuse their
	///   names, so an older side file left in place would bring its overrides back when this save is loaded.
	/// - Any other state: creates `folder` if it is missing, writes the state to a temporary file next to the side
	///   file, then renames the temporary file over the side file. The side file is therefore always the older one or
	///   the new one, never half written.
	/// On failure, the older side file is kept as it was, the temporary file is deleted when Windows allows it, and
	/// `error` says why. If the game stops between the write and the rename, the temporary file stays, and the next
	/// save of that name overwrites it.
	inline SideFileWrite saveSideFile(const std::filesystem::path& folder, const std::string& fileName,
		const std::string& text, std::string& error)
	{
		const auto path = folder / fileName;
		if (text.empty()) {
			std::error_code ec;
			const bool removed = std::filesystem::remove(path, ec);
			if (ec) {
				error = ec.message();
				return SideFileWrite::Failed;
			}
			return removed ? SideFileWrite::Removed : SideFileWrite::Untouched;
		}

		std::error_code ec;
		std::filesystem::create_directories(folder, ec);
		if (ec) {
			error = "cannot create " + PathToUtf8(folder) + ": " + ec.message();
			return SideFileWrite::Failed;
		}

		// Write a temporary file, then rename it over the side file: a write that fails half-way, or a crash, leaves
		// the previous side file whole instead of truncated.
		auto temporary = path;
		temporary += kTemporaryExtension;
		{
			std::ofstream out(temporary, std::ios::out | std::ios::trunc);
			out << text;
			out.close();
			if (!out) {
				std::filesystem::remove(temporary, ec);
				error = "cannot write " + PathToUtf8(temporary);
				return SideFileWrite::Failed;
			}
		}
		std::filesystem::rename(temporary, path, ec);
		if (ec) {
			error = "cannot replace " + PathToUtf8(path) + ": " + ec.message();
			std::filesystem::remove(temporary, ec);
			return SideFileWrite::Failed;
		}
		return SideFileWrite::Written;
	}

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
