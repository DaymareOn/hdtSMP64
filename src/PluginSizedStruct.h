#pragma once

#include <algorithm>
#include <cstdint>
#include <cstring>
#include <type_traits>

namespace hdt
{
	// @brief Copies a caller's struct whose first field is its size, which an older or newer header may have made shorter or longer.
	// Fields the caller does not have keep their value in own. False when the size is unusable.
	template <class T>
	bool readSized(const T& caller, T& own)
	{
		static_assert(std::is_trivially_copyable_v<T>);
		const std::uint32_t size = caller.size;
		if (size < sizeof(size)) {
			return false;
		}
		std::memcpy(&own, &caller, std::min<std::size_t>(size, sizeof(T)));
		own.size = sizeof(T);
		return true;
	}

	// @brief Fills as much of a caller's struct as its size says it has, and keeps that size.
	template <class T>
	bool writeSized(const T& own, T& caller)
	{
		static_assert(std::is_trivially_copyable_v<T>);
		const std::uint32_t size = caller.size;
		if (size < sizeof(size)) {
			return false;
		}
		std::memcpy(&caller, &own, std::min<std::size_t>(size, sizeof(T)));
		caller.size = size;
		return true;
	}
}
