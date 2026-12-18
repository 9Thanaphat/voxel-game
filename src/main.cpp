#include "core/App.hpp"

#include <cstdio>
#include <exception>
#include <string_view>

int main(int argc, char* argv[]) {
    try {
        voxel::AppConfig config{};
        for (int i = 1; i < argc; ++i) {
            if (std::string_view(argv[i]) == "--smoke-test") {
                config.smokeTest = true;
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
