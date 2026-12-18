#include "core/App.hpp"

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <string_view>

int main(int argc, char* argv[]) {
    try {
        voxel::AppConfig config{};
        for (int i = 1; i < argc; ++i) {
            const std::string_view arg(argv[i]);
            if (arg == "--smoke-test") {
                config.smokeTest = true;
            } else if (arg == "--seed" && i + 1 < argc) {
                config.world.seed = std::atoi(argv[++i]);
            } else if (arg == "--radius" && i + 1 < argc) {
                const int r = std::clamp(std::atoi(argv[++i]), 1, 16);
                config.world.horizontalRadius = r;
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
