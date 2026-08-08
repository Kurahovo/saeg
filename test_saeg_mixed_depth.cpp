#include <cstdio>
#include <vector>

#include "core/saeg_mixed_depth.hpp"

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

    Capsule capsule;
    capsule.a = {-30.0, 0.0};
    capsule.b = {30.0, 0.0};
    capsule.r = 5.0;

    Circle circle;
    circle.center = {10.0, 0.0};
    circle.r = 8.0;

    bool added = add_deeper_circle_with_capsule(
        s,
        circle,
        capsule,
        -30.0,
        -20.0
    );

    check(added, "mixed depth added");
    check(s.patches.size() == 3, "mixed depth patches");
    check(s.edges.size() > 0, "mixed depth edges exist");

    check(near_eq(height_at_scene(s, {10.0, 0.0}), -30.0), "height circle center");
    check(near_eq(height_at_scene(s, {10.0, 7.0}), -30.0), "height circle only");
    check(near_eq(height_at_scene(s, {-20.0, 0.0}), -20.0), "height capsule only");
    check(near_eq(height_at_scene(s, {5.0, 0.0}), -30.0), "height overlap");
    check(near_eq(height_at_scene(s, {0.0, 30.0}), 0.0), "height outside");

    check(count_wall_height(s, 20.0) > 0, "wall capsule top exists");
    check(count_wall_height(s, 30.0) > 0, "wall circle top exists");
    check(count_wall_height(s, 10.0) > 0, "wall internal exists");

    if (failures == 0) {
        printf("ALL TESTS PASS\n");
    } else {
        printf("FAILURES: %d\n", failures);
    }

    return failures;
}
