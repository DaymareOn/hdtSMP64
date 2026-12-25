#include "CpuFeatures.h"

#include <Windows.h>

namespace
{
	// CMakeLists.txt sets FSMP_BUILD from the /arch option of the rest of the plugin.
	constexpr auto kThisBuild = hdt::cpu::Build::FSMP_BUILD;

	hdt::cpu::Support g_support{};

	/// Tests the CPU for what this build needs. When something is missing, tells the player what to do and returns
	/// non-zero, which makes LoadLibrary fail: the plugin stays out and SKSE lists it as not loaded.
	///
	/// The message box opens while Windows loads the DLL, which Microsoft advises against. No later moment exists:
	/// the plugin's own initialisers run next and may already use the missing instructions.
	int __cdecl refuseUnsupportedCpu() noexcept
	{
		using namespace hdt::cpu;

		g_support = testFeatures(reportedFeatures(readRegisters()), kThisBuild, runs);
		const auto best = bestBuild(g_support.working);
		if (best >= kThisBuild)
			return 0;

		char message[512];
		if (best == Build::None) {
			wsprintfA(message,
				"Your CPU doesn't support the SSE 4.1 instruction set, which every version of FSMP needs.\n\n"
				"FSMP can't run on this computer. Please uninstall it.");
		} else {
			wsprintfA(message,
				"You installed the \"%s\" version of FSMP, but your CPU or your Windows doesn't support it.\n\n"
				"Please install FSMP again and choose \"%s\" in the installer.",
				installerOption(kThisBuild), installerOption(best));
		}
		MessageBoxA(nullptr, message, "FSMP - Faster HDT-SMP", MB_OK | MB_ICONERROR | MB_SETFOREGROUND);
		return 1;
	}
}

namespace hdt::cpu
{
	Build loadedBuild() noexcept
	{
		return kThisBuild;
	}

	const Support& supportAtLoad() noexcept
	{
		return g_support;
	}
}

// The C runtime calls the functions listed in .CRT$XI* before any C++ initialiser of the DLL, and stops the load when
// one of them returns non-zero.
#pragma section(".CRT$XIB", long, read)
extern "C" __declspec(allocate(".CRT$XIB")) int(__cdecl* const fsmpRefuseUnsupportedCpu)() = refuseUnsupportedCpu;
