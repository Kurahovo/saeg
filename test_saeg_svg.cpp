#include <cstdio>

#include "core/saeg_hole.hpp"
#include "core/saeg_svg.hpp"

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
    Scene s = create_stock_scene(-60.0, -60.0, 60.0, 60.0);

    Capsule horizontal;
    horizontal.a = {-40.0, 0.0};
    horizontal.b = {40.0, 0.0};
    horizontal.r = 5.0;

    Capsule vertical;
    vertical.a = {0.0, -40.0};
    vertical.b = {0.0, 40.0};
    vertical.r = 5.0;

    add_capsule_union_patch(s, horizontal, vertical, -15.0);

    Circle hole;
    hole.center = {20.0, 20.0};
    hole.r = 8.0;

    add_circle_hole(s, hole, -25.0);

    bool written = write_scene_svg(s, "saeg_debug.svg");

    check(written, "svg written");

    if (written) {
        printf("SVG file: saeg_debug.svg\n");
    }

    if (failures == 0) {
        printf("ALL TESTS PASS\n");
    } else {
        printf("FAILURES: %d\n", failures);
    }

    return failures;
}
