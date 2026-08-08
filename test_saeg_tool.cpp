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
        "G0 X0 Y0\n"
        "G1 Z-5\n"
        "G1 X40 Y0\n"
        "D4\n"
        "G0 X0 Y20\n"
        "G1 Z-5\n"
        "G1 X40 Y20\n";

    Scene s = create_stock_scene(-20.0, -20.0, 60.0, 40.0);

    std::istringstream in(text);

    parse_gcode(in, s, 5.0);

    check(near_eq(height_at_scene(s, {20.0, 4.0}), -5.0), "big tool edge");
    check(near_eq(height_at_scene(s, {20.0, 8.0}), 0.0), "big tool outside");

    check(near_eq(height_at_scene(s, {20.0, 21.0}), -5.0), "small tool inside");
    check(near_eq(height_at_scene(s, {20.0, 24.0}), 0.0), "small tool outside");

    if (failures == 0) {
        printf("ALL TESTS PASS\n");
    } else {
        printf("FAILURES: %d\n", failures);
    }

    return failures;
}
