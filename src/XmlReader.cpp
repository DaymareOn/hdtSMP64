#include "XmlReader.h"
#include "hdtStringUtils.h"
#include <charconv>

namespace hdt
{
	static inline float convertFloat(const std::string& str)
	{
		// Trim first (from_chars rejects surrounding spaces), then turn a decimal
		// comma into a point so locale-independent parsing still accepts it.
		std::string s = TrimAsciiWhitespace(str);
		size_t start_pos = s.find(",");
		if (start_pos != std::string::npos)
			s.replace(start_pos, 1, ".");

		float ret{};
		const char* begin = s.data();
		const char* end = begin + s.size();
		// strtof accepted a leading '+'; from_chars doesn't, so skip it.
		if (begin != end && *begin == '+')
			++begin;
		auto [ptr, ec] = std::from_chars(begin, end, ret);
		if (ec != std::errc() || ptr != end)
			throw std::string("not a float value");
		return ret;
	}

	static inline int convertInt(const std::string& str)
	{
		// Trim first: from_chars rejects surrounding spaces and a leading '+'.
		std::string s = TrimAsciiWhitespace(str);
		const char* begin = s.data();
		const char* end = begin + s.size();
		if (begin != end && *begin == '+')
			++begin;

		int radix = 10;
		if (!s.compare(0, 2, "0x")) {
			radix = 16;
			begin += 2;
		} else if (s.length() > 1 && s[0] == '0') {
			begin += 1;
			radix = 8;
		}

		int ret{};
		auto [ptr, ec] = std::from_chars(begin, end, ret, radix);
		if (ec != std::errc() || ptr != end)
			throw std::string("not a int value");
		return ret;
	}

	static inline bool convertBool(const std::string& str)
	{
		const std::string s = TrimAsciiWhitespace(str);
		if (s == "true" || s == "1")
			return true;
		if (s == "false" || s == "0")
			return false;
		throw std::string("not a boolean");
	}

	bool XMLReader::Inspect()
	{
		if (Base::GetInspected() == Inspected::EmptyElementTag && isEmptyStart)
			return isEmptyStart = false, true;
		if (!Base::Inspect())
			return false;
		if (Base::GetInspected() == Inspected::EmptyElementTag)
			isEmptyStart = true;
		return true;
	}

	Xml::Inspected XMLReader::GetInspected()
	{
		auto ret = Base::GetInspected();
		if (ret == Inspected::EmptyElementTag) {
			if (isEmptyStart)
				return Inspected::StartTag;
			return Inspected::EndTag;
		}
		return ret;
	}

	void XMLReader::skipCurrentElement()
	{
		if (GetInspected() == Inspected::EndTag)
			return;

		int currentDepth = 1;
		while (currentDepth && Inspect()) {
			switch (GetInspected()) {
			case Inspected::StartTag:
				++currentDepth;
				break;
			case Inspected::EndTag:
				--currentDepth;
				break;
			default:
				break;
			}
		}
	}

	void XMLReader::nextStartElement()
	{
		while (Inspect() && GetInspected() != Inspected::StartTag);
	}

	bool XMLReader::hasAttribute(const std::string& a_name)
	{
		for (size_t i = 0; i < GetAttributesCount(); ++i) {
			auto attr = GetAttributeAt(i);
			if (attr.Name == a_name)
				return true;
		}
		return false;
	}

	std::string XMLReader::getAttribute(const std::string& a_name)
	{
		for (size_t i = 0; i < GetAttributesCount(); ++i) {
			auto attr = GetAttributeAt(i);
			if (attr.Name == a_name)
				return attr.Value;
		}
		throw std::string("missing attribute : " + a_name);
	}

	std::string XMLReader::getAttribute(const std::string& a_name, const std::string& def)
	{
		for (size_t i = 0; i < GetAttributesCount(); ++i) {
			auto attr = GetAttributeAt(i);
			if (attr.Name == a_name)
				return attr.Value;
		}
		return def;
	}

	float XMLReader::getAttributeAsFloat(const std::string& a_name)
	{
		return convertFloat(getAttribute(a_name));
	}

	int XMLReader::getAttributeAsInt(const std::string& a_name)
	{
		return convertInt(getAttribute(a_name));
	}

	bool XMLReader::getAttributeAsBool(const std::string& a_name)
	{
		return convertBool(getAttribute(a_name));
	}

	std::string XMLReader::readText()
	{
		Inspect();
		auto ret = GetValue();
		skipCurrentElement();
		return ret;
	}

	float XMLReader::readFloat()
	{
		Inspect();
		auto ret = convertFloat(GetValue());
		skipCurrentElement();
		return ret;
	}

	int XMLReader::readInt()
	{
		Inspect();
		auto ret = convertInt(GetValue());
		skipCurrentElement();
		return ret;
	}

	bool XMLReader::readBool()
	{
		Inspect();
		auto ret = convertBool(GetValue());
		skipCurrentElement();
		return ret;
	}

	btVector3 XMLReader::readVector3()
	{
		float x = getAttributeAsFloat("x");
		float y = getAttributeAsFloat("y");
		float z = getAttributeAsFloat("z");
		skipCurrentElement();
		return btVector3(x, y, z);
	}

	btQuaternion XMLReader::readQuaternion()
	{
		float x = getAttributeAsFloat("x");
		float y = getAttributeAsFloat("y");
		float z = getAttributeAsFloat("z");
		float w = getAttributeAsFloat("w");
		skipCurrentElement();
		btQuaternion q(x, y, z, w);
		if (btFuzzyZero(q.length2()))
			q = btQuaternion::getIdentity();
		else
			q.normalize();
		return q;
	}

	btQuaternion XMLReader::readAxisAngle()
	{
		float x = getAttributeAsFloat("x");
		float y = getAttributeAsFloat("y");
		float z = getAttributeAsFloat("z");
		float w = getAttributeAsFloat("angle");
		skipCurrentElement();
		btQuaternion q;
		btVector3 axis(x, y, z);
		if (axis.fuzzyZero()) {
			axis.setX(1);
			w = 0;
		} else
			axis.normalize();
		q.setRotation(axis, w);
		return q;
	}

	btTransform XMLReader::readTransform()
	{
		btTransform ret(btTransform::getIdentity());
		while (Inspect()) {
			switch (GetInspected()) {
			case Inspected::StartTag:
				if (GetName() == "basis")
					ret.setRotation(readQuaternion());
				else if (GetName() == "basis-axis-angle")
					ret.setRotation(readAxisAngle());
				else if (GetName() == "origin")
					ret.setOrigin(readVector3());
				break;
			case Inspected::EndTag:
				return ret;
			default:
				break;
			}
		}
		return ret;
	}
}
