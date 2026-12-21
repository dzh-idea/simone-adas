#include <windows.h>

#include <array>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <string>

namespace {
namespace fs = std::filesystem;

// Read the header only. --check never loads a DLL or opens a socket.
bool x64Library(const fs::path& p) {
    std::ifstream stream(p, std::ios::binary);
    IMAGE_DOS_HEADER dos{};
    DWORD signature{};
    IMAGE_FILE_HEADER file{};
    if (!stream.read(reinterpret_cast<char*>(&dos), sizeof dos) || dos.e_magic != IMAGE_DOS_SIGNATURE ||
        dos.e_lfanew < static_cast<LONG>(sizeof dos))
        return false;
    stream.seekg(dos.e_lfanew);
    return stream.read(reinterpret_cast<char*>(&signature), sizeof signature) &&
           signature == IMAGE_NT_SIGNATURE &&
           stream.read(reinterpret_cast<char*>(&file), sizeof file) &&
           file.Machine == IMAGE_FILE_MACHINE_AMD64 && (file.Characteristics & IMAGE_FILE_DLL);
}

bool inspect(const fs::path& dir, const char* file) {
    std::error_code ec;
    const auto full = dir / file;
    if (dir.empty() || !fs::is_regular_file(full, ec)) {
        std::cerr << "Missing " << file << '\n';
        return false;
    }
    if (!x64Library(full)) {
        std::cerr << "Invalid or non-x64 DLL: " << file << '\n';
        return false;
    }
    return true;
}
} // namespace

int application(int argc, char** argv) try {
    const bool check = argc == 2 && std::string(argv[1]) == "--check";
    if (argc == 2 && std::string(argv[1]) == "--help") {
        std::cout << "SimOne competition client (simulation only)\n"
                     "Set SIMONE_RUNTIME_DIR to the absolute path of the matching authorized x64 DLLs.\n"
                     "  --check    inspect DLL headers without loading the simulator\n"
                     "  --host IP --port N --vehicle ID --config FILE --log NEW.csv\n"
                     "  [--camera ID | --sensor ID] [--radar ID ...] | --truth\n"
                     "  [--parking | --merge left|right]    See docs/simone.md\n";
        return 0;
    }
    std::array<wchar_t, 32768> buffer{};
    DWORD n = GetModuleFileNameW(nullptr, buffer.data(), static_cast<DWORD>(buffer.size()));
    if (n == 0 || n >= buffer.size())
        return 3;
    const auto app = fs::path(buffer.data()).parent_path();
    n = GetEnvironmentVariableW(L"SIMONE_RUNTIME_DIR", buffer.data(), static_cast<DWORD>(buffer.size()));
    const fs::path runtime = n && n < buffer.size() ? fs::path(buffer.data()) : fs::path{};
    bool ok = inspect(app, "simone_nevc.dll");
    if (!runtime.is_absolute()) {
        std::cerr << "Set SIMONE_RUNTIME_DIR to the authorized kit's absolute x64 DLL directory.\n";
        ok = false;
    }
    for (auto dll : {"SimOneAPI.dll", ADAS_HDMAP_FILE, "SSD.dll"})
        if (!inspect(runtime.is_absolute() ? runtime : fs::path{}, dll))
            ok = false;
    if (!ok) {
        std::cerr << "SimOne runtime unavailable. No bridge connection or offline fallback.\n";
        return 3;
    }
    if (check) {
        std::cout << "x64 headers present only. SDK version, dependency loading and BridgeIO untested.\n";
        return 0;
    }
    // Do not search arbitrary working directories or inherited PATH entries.
    SetErrorMode(SEM_FAILCRITICALERRORS | SEM_NOOPENFILEERRORBOX);
    if (!SetDefaultDllDirectories(LOAD_LIBRARY_SEARCH_SYSTEM32 | LOAD_LIBRARY_SEARCH_USER_DIRS) ||
        !AddDllDirectory(runtime.c_str())) {
        std::cerr << "Cannot set SDK dependency directory, Windows error " << GetLastError() << '\n';
        return 3;
    }
    auto module = LoadLibraryExW((app / "simone_nevc.dll").c_str(), nullptr,
                                  LOAD_LIBRARY_SEARCH_SYSTEM32 | LOAD_LIBRARY_SEARCH_USER_DIRS);
    if (!module) {
        const auto err = GetLastError();
        std::cerr << "Cannot load NEVC adapter, Windows error " << err
                  << ". Check matching SDK version, indirect DLLs and VC++ x64 runtime.\n";
        return 3;
    }
    const auto entry = GetProcAddress(module, "RunSimOneSession");
    if (!entry) {
        std::cerr << "RunSimOneSession export missing\n";
        return 3;
    }
    using Session = int (*)(int, char**);
    Session run{};
    static_assert(sizeof(run) == sizeof(entry));
    std::memcpy(&run, &entry, sizeof run);
    return run(argc, argv);
} catch (const std::exception& e) {
    std::cerr << "SimOne startup failed: " << e.what() << '\n';
    return 3;
}
