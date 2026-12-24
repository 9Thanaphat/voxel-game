#include "core/App.hpp"

#include <algorithm>
#include <charconv>
#include <cstdio>
#include <exception>
#include <string_view>

namespace {

void printUsage(const char* program) {
    std::fprintf(
        stderr,
        "Usage: %s [--smoke-test] [--seed <int>] [--radius <1..32>] [--help]\n",
        program);
}

[[nodiscard]] bool parseI32(std::string_view text, int& out) noexcept {
    if (text.empty()) {
        return false;
    }
    int value = 0;
    const char* const begin = text.data();
    const char* const end = begin + text.size();
    const auto [ptr, ec] = std::from_chars(begin, end, value);
    if (ec != std::errc{} || ptr != end) {
        return false;
    }
    out = value;
    return true;
}

} // namespace

int main(int argc, char* argv[]) {
    try {
        voxel::AppConfig config{};
        for (int i = 1; i < argc; ++i) {
            const std::string_view arg(argv[i]);
            if (arg == "--smoke-test") {
                config.smokeTest = true;
            } else if (arg == "--preview-anim") {
                if (i + 1 >= argc) {
                    std::fprintf(stderr, "Missing directory for --preview-anim\n");
                    return 1;
                }
                config.previewAnimDir = argv[++i];
            } else if (arg == "--preview-carve") {
                if (i + 1 >= argc) {
                    std::fprintf(stderr, "Missing directory for --preview-carve\n");
                    return 1;
                }
                config.previewCarveDir = argv[++i];
            } else if (arg == "--preview-trees") {
                if (i + 1 >= argc) {
                    std::fprintf(stderr, "Missing directory for --preview-trees\n");
                    return 1;
                }
                config.previewTreesDir = argv[++i];
            } else if (arg == "--help" || arg == "-h") {
                printUsage(argv[0]);
                return 0;
            } else if (arg == "--seed" || arg == "--radius") {
                if (i + 1 >= argc) {
                    std::fprintf(stderr, "Missing value for %.*s\n",
                                 static_cast<int>(arg.size()), arg.data());
                    printUsage(argv[0]);
                    return 1;
                }
                const std::string_view value(argv[++i]);
                int parsed = 0;
                if (!parseI32(value, parsed)) {
                    std::fprintf(stderr, "Invalid integer for --%.*s: '%.*s'\n",
                                 static_cast<int>(arg.size() - 2U), arg.data() + 2U,
                                 static_cast<int>(value.size()), value.data());
                    printUsage(argv[0]);
                    return 1;
                }
                if (arg == "--seed") {
                    config.world.seed = parsed;
                } else {
                    config.world.horizontalRadius = std::clamp(parsed, 1, 32);
                }
            } else {
                std::fprintf(stderr, "Unknown argument: '%.*s'\n",
                             static_cast<int>(arg.size()), arg.data());
                printUsage(argv[0]);
                return 1;
            }
        }

        voxel::App app(config);
        return app.run();
    } catch (const std::exception& ex) {
        std::fprintf(stderr, "Fatal error: %s\n", ex.what());
        return 1;
    } catch (...) {
        std::fprintf(stderr, "Fatal error: unknown exception\n");
        return 1;
    }
}
