// Pass portable UTF-8 arguments to the application. A Windows narrow argv
// can lose characters before the program ever sees a configuration path.
int application(int argc, char** argv);
#ifdef _WIN32
#include <filesystem>
#include <iostream>
#include <string>
#include <vector>

int wmain(int argc, wchar_t** argv) try {
    std::vector<std::string> storage;
    std::vector<char*> args;
    for (int i = 0; i < argc; ++i)
        storage.push_back(std::filesystem::path(argv[i]).u8string());
    for (auto& value : storage)
        args.push_back(value.data());
    args.push_back(nullptr);
    return application(argc, args.data());
} catch (const std::exception& e) {
    std::cerr << "Argument error: " << e.what() << '\n';
    return 2;
}
#else
int main(int argc, char** argv) {
    return application(argc, argv);
}
#endif
