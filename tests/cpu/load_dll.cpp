// load_dll <path of a DLL> - loads a build of the plugin without the game, prints what Windows answers, and prints and
// closes the message boxes the DLL opens meanwhile.
//
// It shows what the CPU check does with a real build, for example one that CI built:
//   gh run download <run id> -n raw-vs2022-windows-avx512
//
// - The CPU lacks something: the box of FSMP, then "Refused" with the error 0x45A.
// - The CPU check passes: the box "Failed to obtain file version info", then the program ends. It comes from
//   CommonLibSSE, which looks for the game's version, so the DLL loads no further outside the game.
#include <Windows.h>
#include <cstdio>

namespace
{
	/// Windows calls this on the loading thread just before it activates a window. The text of a message box is already
	/// set at that moment, so it is printed, and the box is told to close.
	LRESULT CALLBACK closeMessageBox(int code, WPARAM window, LPARAM details)
	{
		constexpr int kMessageTextId = 0xFFFF;
		constexpr char kDialogClass[] = "#32770";

		const auto box = reinterpret_cast<HWND>(window);
		char className[16]{};
		if (code == HCBT_ACTIVATE && GetClassNameA(box, className, sizeof className) && lstrcmpA(className, kDialogClass) == 0) {
			char text[1024]{};
			GetDlgItemTextA(box, kMessageTextId, text, sizeof text);
			std::printf("Message box: %s\n", text);
			PostMessageA(box, WM_CLOSE, 0, 0);
		}
		return CallNextHookEx(nullptr, code, window, details);
	}
}

/// Exits with 0 when the DLL loads and 1 when it is refused. The output is not buffered, because the DLL can end the
/// program before main returns.
int main(int argc, char** argv)
{
	if (argc != 2) {
		std::printf("Usage: load_dll <path of a DLL>\n");
		return 2;
	}
	setvbuf(stdout, nullptr, _IONBF, 0);
	SetWindowsHookExA(WH_CBT, closeMessageBox, nullptr, GetCurrentThreadId());

	if (LoadLibraryA(argv[1])) {
		std::printf("Loaded\n");
		return 0;
	}
	std::printf("Refused, error 0x%lX\n", GetLastError());
	return 1;
}
