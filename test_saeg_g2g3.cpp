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
        "G0 X10 Y0\n"
        "G1 Z-5\n"
        "G3 X10 Y0 I-10 J0\n";

    Scene s = create_stock_scene(-30.0, -30.0, 30.0, 30.0);

    std::istringstream in(text);

    parse_gcode(in, s, 5.0);

    check(near_eq(height_at_scene(s, {10.0, 0.0}), -5.0), "ring right");
    check(near_eq(height_at_scene(s, {0.0, 10.0}), -5.0), "ring top");
    check(near_eq(height_at_scene(s, {6.0, 0.0}), -5.0), "ring inner edge");
    check(near_eq(height_at_scene(s, {14.0, 0.0}), -5.0), "ring outer edge");
    check(near_eq(height_at_scene(s, {0.0, 0.0}), 0.0), "center not cut");
    check(near_eq(height_at_scene(s, {4.0, 0.0}), 0.0), "inside hole not cut");

    if (failures == 0) {
        printf("ALL TESTS PASS\n");
    } else {
        printf("FAILURES: %d\n", failures);
    }

    return failures;
}
