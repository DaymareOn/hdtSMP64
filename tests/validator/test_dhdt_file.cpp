// DynamicHDT side-file tests: the text format of `<save name>.dhdt` (src/dhdtFile.h). The expected texts and entries are
// written by hand from the format OverrideManager has always used, so a change to the format shows here.

#include "dhdtFile.h"

#include <doctest/doctest.h>

#include <cstring>
#include <filesystem>
#include <format>
#include <fstream>
#include <optional>
#include <sstream>

namespace
{
	std::vector<hdt::dhdt::OverrideEntry> parse(const std::string& text)
	{
		std::istringstream in(text);
		return hdt::dhdt::parseOverrides(in);
	}

	// A fresh, empty folder under the system temp folder, removed with everything in it at the end of the test.
	struct TempFolder
	{
		std::filesystem::path path;

		/// Creates the folder, named after this process and a counter so two tests or two test runs never share one,
		/// and empties it first in case a crashed run left it behind.
		TempFolder()
		{
			static int counter = 0;
			path = std::filesystem::temp_directory_path() /
			       std::format("hdt_dhdt_test_{}_{}", ::GetCurrentProcessId(), ++counter);
			std::filesystem::remove_all(path);
			std::filesystem::create_directories(path);
		}
		/// Deletes the folder and everything in it. A test may make a file read-only, so write access is given back to
		/// every file first; errors are ignored, since a folder left behind only wastes space.
		~TempFolder()
		{
			std::error_code ec;
			for (const auto& entry : std::filesystem::recursive_directory_iterator(path, ec))
				std::filesystem::permissions(entry.path(), std::filesystem::perms::owner_write,
					std::filesystem::perm_options::add, ec);
			std::filesystem::remove_all(path, ec);
		}
	};

	/// The whole text of the file at `path`, or an empty text when the file cannot be opened.
	std::string readFile(const std::filesystem::path& path)
	{
		std::ifstream in(path, std::ios::in);
		std::stringstream text;
		text << in.rdbuf();
		return text.str();
	}

	void writeFile(const std::filesystem::path& path, const std::string& text)
	{
		std::ofstream out(path, std::ios::out);
		out << text;
	}
}

TEST_CASE("a side file written by DynamicHDT is read back entry by entry, in file order")
{
	const std::string file =
		"00000014 2\n"
		"meshes/armor/a.xml\tmeshes/armor/b.xml\n"
		"meshes/hair/c.xml\tmeshes/hair/d long name.xml\n"
		"\n"
		"FF000801 1\n"
		"x.xml\ty.xml\n";

	const std::vector<hdt::dhdt::OverrideEntry> expected = {
		{ 0x00000014, "meshes/armor/a.xml", "meshes/armor/b.xml" },
		{ 0x00000014, "meshes/hair/c.xml", "meshes/hair/d long name.xml" },
		{ 0xFF000801, "x.xml", "y.xml" },
	};
	CHECK(parse(file) == expected);
}

TEST_CASE("the overrides are written as a header line per actor and one tab-separated line per override")
{
	hdt::dhdt::OverrideMap overrides;
	overrides[0x00000014]["meshes/armor/a.xml"] = "meshes/armor/b.xml";
	CHECK(hdt::dhdt::formatOverrides(overrides) == "00000014 1\nmeshes/armor/a.xml\tmeshes/armor/b.xml\n");

	hdt::dhdt::OverrideMap oneActor;
	oneActor[0xFF000801]["x.xml"] = "y.xml";
	CHECK(hdt::dhdt::formatOverrides(oneActor) == "FF000801 1\nx.xml\ty.xml\n");
}

TEST_CASE("a removed override (empty) is not written, nor an actor left with none")
{
	hdt::dhdt::OverrideMap overrides;
	overrides[0x00000014]["kept.xml"] = "new.xml";
	overrides[0x00000014]["removed.xml"] = "";
	overrides[0x00000015]["removed.xml"] = "";

	CHECK(hdt::dhdt::formatOverrides(overrides) == "00000014 1\nkept.xml\tnew.xml\n");
	CHECK(hdt::dhdt::formatOverrides({}).empty());
}

TEST_CASE("formatting then parsing gives back every override of several actors")
{
	hdt::dhdt::OverrideMap overrides;
	overrides[0x00000014]["a.xml"] = "b.xml";
	overrides[0x00000014]["c.xml"] = "d.xml";
	overrides[0x0001A2B3]["e.xml"] = "f.xml";
	overrides[0xFF000801]["g.xml"] = "h.xml";

	hdt::dhdt::OverrideMap readBack;
	for (const auto& entry : parse(hdt::dhdt::formatOverrides(overrides)))
		readBack[entry.actorFormID][entry.originalFile] = entry.overrideFile;
	CHECK(readBack == overrides);
}

TEST_CASE("a save's side file is named after the save, the same at save and at load")
{
	// kSaveGame passes the name without extension, kPreLoadGame with the save's ".ess".
	const std::string name = "Save12_A1B2C3D4_0_4C796469_Whiterun_000123_20261201101500_7_1";
	const auto atSave = hdt::dhdt::sideFileName(name.c_str(), static_cast<uint32_t>(name.size()), false);
	const auto atLoad = hdt::dhdt::sideFileName((name + ".ess").c_str(), static_cast<uint32_t>(name.size() + 4), true);
	REQUIRE(atSave.has_value());
	CHECK(*atSave == name + ".dhdt");
	CHECK(atLoad == atSave);
	CHECK(hdt::dhdt::sideFileName("Quicksave.ESS", 13, true) == std::optional<std::string>("Quicksave.dhdt"));
}

TEST_CASE("a save whose own name ends in .ess keeps its side file")
{
	// Saved as "foo.ess", loaded as "foo.ess.ess": only the extension SKSE adds at load is removed.
	const auto atSave = hdt::dhdt::sideFileName("foo.ess", 7, false);
	CHECK(atSave == std::optional<std::string>("foo.ess.dhdt"));
	CHECK(hdt::dhdt::sideFileName("foo.ess.ess", 11, true) == atSave);
}

TEST_CASE("a save name with dots inside or at the end keeps its side file")
{
	CHECK(hdt::dhdt::sideFileName("Wait... what", 12, false) == std::optional<std::string>("Wait... what.dhdt"));
	CHECK(hdt::dhdt::sideFileName("Wait... what.ess", 16, true) == std::optional<std::string>("Wait... what.dhdt"));
	CHECK(hdt::dhdt::sideFileName("Hmm...", 6, false) == std::optional<std::string>("Hmm....dhdt"));
}

TEST_CASE("a save name that is not a plain file name gets no side file")
{
	for (const char* name : { "", ".", "..", ".ess", "..\\..\\Skyrim", "../x", "a/b", "a\\b", "C:x", "a*b", "a?b", "a\"b",
			 "a<b", "a>b", "a|b", "tab\there" }) {
		CAPTURE(name);
		CHECK_FALSE(hdt::dhdt::sideFileName(name, static_cast<uint32_t>(std::strlen(name)), true).has_value());
	}
	CHECK_FALSE(hdt::dhdt::sideFileName(nullptr, 0, false).has_value());
}

TEST_CASE("the save name ends at the message length even without a terminating NUL")
{
	const char unterminated[] = { 'A', 'B', 'C', 'X', 'Y' };
	CHECK(hdt::dhdt::sideFileName(unterminated, 3, false) == std::optional<std::string>("ABC.dhdt"));
	CHECK(hdt::dhdt::sideFileName("ABC\0DEF", 8, false) == std::optional<std::string>("ABC.dhdt"));
}

TEST_CASE("a message length of 0 means the name ends at its NUL")
{
	CHECK(hdt::dhdt::sideFileName("ABC", 0, false) == std::optional<std::string>("ABC.dhdt"));
	CHECK(hdt::dhdt::sideFileName("ABC.ess", 0, true) == std::optional<std::string>("ABC.dhdt"));
	CHECK_FALSE(hdt::dhdt::sideFileName("", 0, false).has_value());
}

TEST_CASE("a double-byte character whose second byte is a backslash is part of the name")
{
	// 0x95 0x5C is one character on code page 932; on a single-byte code page 0x5C is a separator and the name is refused.
	const bool doubleByte = IsDBCSLeadByte(0x95) != 0;
	CHECK(hdt::dhdt::isPlainFileName("\x95\x5C.dhdt") == doubleByte);
	CHECK(hdt::dhdt::isPlainFileName("\x95") == !doubleByte);
}

// Device names (CON, COM1…) are left out: whether Windows opens them as a device inside a folder depends on the
// Windows version, and isPlainFileName follows the running one.
TEST_CASE("isPlainFileName accepts ordinary names and refuses what Windows would not open as one file")
{
	// 200 characters fit in one path under the probe folder; 300 do not.
	const std::string longName(200, 'n');
	const std::string tooLongName(300, 'n');

	// "\xC9t\xE9" is "Été" in the ANSI code page the game's narrow file names use.
	for (const char* name : { "a.txt", "Save 1.dhdt", "Wait... what.dhdt", "CONSOLE.dhdt", "COM10", "\xC9t\xE9.dhdt", "space ok",
			 "a.b.c", longName.c_str() }) {
		CAPTURE(name);
		CHECK(hdt::dhdt::isPlainFileName(name));
	}
	for (const char* name : { "", ".", "..", "a.", "a ", "a. ", "x/y", "x\\y", "x:y", "a*b", "a?b", "a\"b", "a<b", "a>b",
			 "a|b", "nul\x01.x", "bell\a", "unit\x1F.x", tooLongName.c_str() }) {
		CAPTURE(name);
		CHECK_FALSE(hdt::dhdt::isPlainFileName(name));
	}
}

TEST_CASE("reading stops at the first malformed line and keeps what came before")
{
	const std::vector<hdt::dhdt::OverrideEntry> first = { { 0x00000014, "a.xml", "b.xml" } };

	// A line that is not an actor header (as a newer section marker would be).
	CHECK(parse("00000014 1\na.xml\tb.xml\n#locks v1\n00000015 1\nc.xml\td.xml\n") == first);
	// An override line without a tab.
	CHECK(parse("00000014 2\na.xml\tb.xml\nno tab here\n00000015 1\nc.xml\td.xml\n") == first);
	// A file cut short: the header announces two overrides, one is there.
	CHECK(parse("00000014 2\na.xml\tb.xml\n") == first);
	// Nothing readable.
	CHECK(parse("not a header\n").empty());
	CHECK(parse("").empty());
}

TEST_CASE("saving with DynamicHDT state writes the side file, replacing an older one")
{
	TempFolder folder;
	writeFile(folder.path / "Quicksave.dhdt", "00000014 1\nold.xml\tolder.xml\n");

	std::string error;
	CHECK(hdt::dhdt::saveSideFile(folder.path, "Quicksave.dhdt", "00000014 1\na.xml\tb.xml\n", error) ==
		  hdt::dhdt::SideFileWrite::Written);
	CHECK(readFile(folder.path / "Quicksave.dhdt") == "00000014 1\na.xml\tb.xml\n");
}

TEST_CASE("saving with no DynamicHDT state left removes the older side file of that save name")
{
	// A quicksave name is reused: the file of the previous quicksave would bring its overrides back at load.
	TempFolder folder;
	writeFile(folder.path / "Quicksave.dhdt", "00000014 1\nold.xml\tolder.xml\n");
	writeFile(folder.path / "Other.dhdt", "00000015 1\nx.xml\ty.xml\n");

	std::string error;
	CHECK(hdt::dhdt::saveSideFile(folder.path, "Quicksave.dhdt", "", error) == hdt::dhdt::SideFileWrite::Removed);
	CHECK_FALSE(std::filesystem::exists(folder.path / "Quicksave.dhdt"));
	CHECK(std::filesystem::exists(folder.path / "Other.dhdt"));  // another save's file is left alone

	// No older side file: the save deletes nothing and reports Untouched.
	CHECK(hdt::dhdt::saveSideFile(folder.path, "Quicksave.dhdt", "", error) == hdt::dhdt::SideFileWrite::Untouched);
	CHECK_FALSE(std::filesystem::exists(folder.path / "Quicksave.dhdt"));
}

TEST_CASE("the side-file folder is created when it does not exist yet")
{
	TempFolder folder;
	const auto saves = folder.path / "hdtOverrideSaves";
	REQUIRE_FALSE(std::filesystem::exists(saves));

	std::string error;
	CHECK(hdt::dhdt::saveSideFile(saves, "Save1.dhdt", "00000014 1\na.xml\tb.xml\n", error) ==
		  hdt::dhdt::SideFileWrite::Written);
	CHECK(readFile(saves / "Save1.dhdt") == "00000014 1\na.xml\tb.xml\n");
}

TEST_CASE("a side file that cannot be replaced is kept whole, and no temporary file is left behind")
{
	// A read-only side file stands for any failure to replace it: the old state must survive intact, never truncated.
	TempFolder folder;
	const auto path = folder.path / "Save1.dhdt";
	writeFile(path, "00000014 1\nold.xml\tolder.xml\n");
	// Windows marks a file read-only only when every write permission is removed.
	using std::filesystem::perms;
	std::filesystem::permissions(path, perms::owner_write | perms::group_write | perms::others_write,
		std::filesystem::perm_options::remove);
	REQUIRE_FALSE(std::ofstream(path, std::ios::app).is_open());

	std::string error;
	CHECK(hdt::dhdt::saveSideFile(folder.path, "Save1.dhdt", "00000014 1\na.xml\tb.xml\n", error) ==
		  hdt::dhdt::SideFileWrite::Failed);
	CHECK_FALSE(error.empty());
	CHECK(readFile(path) == "00000014 1\nold.xml\tolder.xml\n");
	CHECK(std::distance(std::filesystem::directory_iterator(folder.path), std::filesystem::directory_iterator()) == 1);
}

TEST_CASE("the side file is replaced in one step: a write that cannot complete leaves the old one untouched")
{
	// A folder in the way of the temporary file makes its write fail. Writing straight into the side file would succeed
	// here, so only a write that goes through the temporary file and a rename gives Failed with the old text intact.
	TempFolder folder;
	const auto path = folder.path / "Save1.dhdt";
	writeFile(path, "00000014 1\nold.xml\tolder.xml\n");
	std::filesystem::create_directory(folder.path / "Save1.dhdt.tmp");

	std::string error;
	CHECK(hdt::dhdt::saveSideFile(folder.path, "Save1.dhdt", "00000014 1\na.xml\tb.xml\n", error) ==
		  hdt::dhdt::SideFileWrite::Failed);
	CHECK_FALSE(error.empty());
	CHECK(readFile(path) == "00000014 1\nold.xml\tolder.xml\n");
}

TEST_CASE("a side-file folder that cannot be created fails the save without writing anything")
{
	TempFolder folder;
	const auto notAFolder = folder.path / "hdtOverrideSaves";
	writeFile(notAFolder, "a file where the folder should be");

	std::string error;
	CHECK(hdt::dhdt::saveSideFile(notAFolder, "Save1.dhdt", "00000014 1\na.xml\tb.xml\n", error) ==
		  hdt::dhdt::SideFileWrite::Failed);
	CHECK_FALSE(error.empty());
	CHECK(readFile(notAFolder) == "a file where the folder should be");
}

TEST_CASE("a successful save leaves only the side file in the folder")
{
	TempFolder folder;
	std::string error;
	REQUIRE(hdt::dhdt::saveSideFile(folder.path, "Save1.dhdt", "00000014 1\na.xml\tb.xml\n", error) ==
			hdt::dhdt::SideFileWrite::Written);
	REQUIRE(hdt::dhdt::saveSideFile(folder.path, "Save1.dhdt", "00000015 1\nc.xml\td.xml\n", error) ==
			hdt::dhdt::SideFileWrite::Written);
	CHECK(readFile(folder.path / "Save1.dhdt") == "00000015 1\nc.xml\td.xml\n");
	CHECK(std::distance(std::filesystem::directory_iterator(folder.path), std::filesystem::directory_iterator()) == 1);
}
