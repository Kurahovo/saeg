#include <cstdio>
#include <vector>

#include "core/saeg_hole.hpp"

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

    Circle outer;
    outer.center = {0.0, 0.0};
    outer.r = 20.0;

    bool added_outer = add_circle_hole(s, outer, -30.0);

    check(added_outer, "outer hole added");
    check(s.patches.size() == 2, "outer hole patches");
    check(s.edges.size() == 2, "outer hole edges");

    check(near_eq(height_at_scene(s, {0.0, 0.0}), -30.0), "outer hole height");
    check(near_eq(height_at_scene(s, {25.0, 0.0}), 0.0), "outside hole height");

    check(count_wall_height(s, 30.0) == 2, "outer wall count");

    Circle inner;
    inner.center = {0.0, 0.0};
    inner.r = 5.0;

    bool added_inner = add_circle_hole(s, inner, -40.0);

    check(added_inner, "nested hole added");
    check(s.patches.size() == 3, "nested patches");
    check(s.edges.size() == 4, "nested edges");

    check(near_eq(height_at_scene(s, {0.0, 0.0}), -40.0), "nested center height");
    check(near_eq(height_at_scene(s, {4.0, 0.0}), -40.0), "nested inside inner");
    check(near_eq(height_at_scene(s, {10.0, 0.0}), -30.0), "outer ring height");

    check(count_wall_height(s, 30.0) == 2, "outer wall after nested");
    check(count_wall_height(s, 10.0) == 2, "nested wall after nested");

    bool shallower = add_circle_hole(s, inner, -20.0);

    check(!shallower, "shallower ignored");
    check(near_eq(height_at_scene(s, {0.0, 0.0}), -40.0), "shallower does not raise");

    bool deeper = add_circle_hole(s, inner, -50.0);

    check(deeper, "deeper accepted");
    check(near_eq(height_at_scene(s, {0.0, 0.0}), -50.0), "deeper lowers");
    check(count_wall_height(s, 20.0) == 2, "deeper nested wall");

    if (failures == 0) {
        printf("ALL TESTS PASS\n");
    } else {
        printf("FAILURES: %d\n", failures);
    }

    return failures;
}
