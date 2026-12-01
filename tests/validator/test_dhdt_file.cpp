// DynamicHDT side-file tests: the text format of `<save name>.dhdt` (src/dhdtFile.h). The expected texts and entries are
// written by hand from the format OverrideManager has always used, so a change to the format shows here.

#include "dhdtFile.h"

#include <doctest/doctest.h>

#include <sstream>

namespace
{
	std::vector<hdt::dhdt::OverrideEntry> parse(const std::string& text)
	{
		std::istringstream in(text);
		return hdt::dhdt::parseOverrides(in);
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
