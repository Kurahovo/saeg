#include <cstdio>
#include <vector>

#include "core/saeg_depth.hpp"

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
    Scene s = create_stock_scene(-100.0, -100.0, 100.0, 100.0);

    Capsule horizontal;
    horizontal.a = {-50.0, 0.0};
    horizontal.b = {50.0, 0.0};
    horizontal.r = 5.0;

    Capsule vertical;
    vertical.a = {0.0, -50.0};
    vertical.b = {0.0, 50.0};
    vertical.r = 5.0;

    bool added = add_two_depth_capsules(s, horizontal, vertical, -20.0, -30.0);

    check(added, "depth scene added");
    check(s.patches.size() == 3, "depth patches");
    check(s.edges.size() == 14, "depth edges");

    check(near_eq(height_at_scene(s, {0.0, 0.0}), -30.0), "depth overlap height");
    check(near_eq(height_at_scene(s, {30.0, 0.0}), -20.0), "shallow only height");
    check(near_eq(height_at_scene(s, {0.0, 30.0}), -30.0), "deep only height");
    check(near_eq(height_at_scene(s, {80.0, 80.0}), 0.0), "outside height");

    check(count_wall_height(s, 20.0) == 6, "wall 20 count");
    check(count_wall_height(s, 30.0) == 6, "wall 30 count");
    check(count_wall_height(s, 10.0) == 2, "wall 10 count");

    if (failures == 0) {
        printf("ALL TESTS PASS\n");
    } else {
        printf("FAILURES: %d\n", failures);
    }

    return failures;
}
