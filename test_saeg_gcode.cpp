#include <cstdio>
#include <sstream>

#include "core/saeg_gcode.hpp"

using namespace saeg;

int failures = 0;

void check(bool ok, const char* name) {
    if (ok) {
        printf("PASS: %s\n", name);
    } else {
        printf("FAIL: %s\n", name);
        ++failures;
    }
}

int main() {
    const char* text =
        "G0 X-40 Y0\n"
        "G1 Z-10\n"
        "G1 X40 Y0\n"
        "G0 X0 Y-40\n"
        "G1 Z-20\n"
        "G1 Y40\n";

    Scene s = create_stock_scene(-60.0, -60.0, 60.0, 60.0);

    std::istringstream in(text);

    bool ok = parse_gcode(in, s, 5.0);

    check(ok, "gcode parsed");
    check(s.regions.size() == 2, "two regions");

    check(near_eq(height_at_scene(s, {20.0, 0.0}), -10.0), "horizontal depth");
    check(near_eq(height_at_scene(s, {0.0, 20.0}), -20.0), "vertical depth");
    check(near_eq(height_at_scene(s, {0.0, 0.0}), -20.0), "overlap depth");
    check(near_eq(height_at_scene(s, {40.0, 40.0}), 0.0), "outside");

    if (failures == 0) {
        printf("ALL TESTS PASS\n");
    } else {
        printf("FAILURES: %d\n", failures);
    }

    return failures;
}
