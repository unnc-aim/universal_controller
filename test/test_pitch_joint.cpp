#include "universal_controller/tools/pitch_joint.hpp"
#include <stdexcept>
#define CHECK(expr) do { if (!(expr)) throw std::runtime_error(#expr); } while (0)
#include <iostream>

int main() {
    using namespace universal_controller::pitch_joint;
    for (int center : {5360, 12, 8190}) {
        for (int world = -20; world <= 25; ++world) {
            for (int tilt = -5; tilt <= 5; ++tilt) {
                const int raw = reference(world, tilt * rad_per_deg, center, -25, 30);
                auto down = measured(raw, center, true, 0, -25, 30);
                CHECK(down && std::abs(*down / rad_per_deg + world + tilt) <= 180.0 / counts);
            }
        }
    }
    CHECK(!measured(5360, 5360, false, 0, -25, 30));
    CHECK(!measured(5360, 5360, true, 1, -25, 30));
    CHECK(!measured(0, 5360, true, 0, -25, 30));
    CHECK(!measured(8192, 5360, true, 0, -25, 30));
    CHECK(reference(30, 5 * rad_per_deg, 5360, -25, 30) == reference(30, 0, 5360, -25, 30));
    std::cout << "PASS: 1518 pitch round trips, faults, limits and wrap\n";
}
