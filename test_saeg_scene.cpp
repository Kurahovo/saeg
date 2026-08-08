#include <cstdio>
#include <vector>

#include "core/saeg_scene.hpp"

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

    check(s.patches.size() == 1, "stock patches initial");

    Capsule horizontal;
    horizontal.a = {-50.0, 0.0};
    horizontal.b = {50.0, 0.0};
    horizontal.r = 5.0;

    Capsule vertical;
    vertical.a = {0.0, -50.0};
    vertical.b = {0.0, 50.0};
    vertical.r = 5.0;

    bool added = add_capsule_union_patch(s, horizontal, vertical, -20.0);

    check(added, "crossing scene added");
    check(s.patches.size() == 2, "crossing patches");
    check(s.edges.size() == 12, "crossing edges");

    check(near_eq(height_at_scene(s, {0.0, 0.0}), -20.0), "crossing height overlap");
    check(near_eq(height_at_scene(s, {30.0, 0.0}), -20.0), "crossing height horizontal arm");
    check(near_eq(height_at_scene(s, {0.0, 30.0}), -20.0), "crossing height vertical arm");
    check(near_eq(height_at_scene(s, {80.0, 80.0}), 0.0), "crossing height outside");

    check(count_wall_height(s, 20.0) == 12, "crossing wall count");

    Scene s2 = create_stock_scene(-100.0, -100.0, 100.0, 100.0);

    Capsule left;
    left.a = {0.0, 0.0};
    left.b = {10.0, 0.0};
    left.r = 2.0;

    Capsule right;
    right.a = {50.0, 0.0};
    right.b = {60.0, 0.0};
    right.r = 2.0;

    bool added2 = add_capsule_union_patch(s2, left, right, -30.0);

    check(added2, "disjoint scene added");
    check(s2.edges.size() == 8, "disjoint edges");

    check(near_eq(height_at_scene(s2, {5.0, 0.0}), -30.0), "disjoint height left");
    check(near_eq(height_at_scene(s2, {55.0, 0.0}), -30.0), "disjoint height right");
    check(near_eq(height_at_scene(s2, {30.0, 0.0}), 0.0), "disjoint height between");

    check(count_wall_height(s2, 30.0) == 8, "disjoint wall count");

    if (failures == 0) {
        printf("ALL TESTS PASS\n");
    } else {
        printf("FAILURES: %d\n", failures);
    }

    return failures;
}
