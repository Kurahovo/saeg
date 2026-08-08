#include <cstdio>
#include <vector>

#include "core/saeg_mixed.hpp"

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

    Circle circle;
    circle.center = {0.0, 30.0};
    circle.r = 5.0;

    Capsule capsule;
    capsule.a = {-20.0, 0.0};
    capsule.b = {20.0, 0.0};
    capsule.r = 3.0;

    bool added = add_circle_capsule_patch(s, circle, capsule, -10.0);

    check(added, "disjoint mixed added");
    check(s.edges.size() == 6, "disjoint mixed edges");
    check(count_wall_height(s, 10.0) == 6, "disjoint mixed wall count");

    check(near_eq(height_at_scene(s, {0.0, 30.0}), -10.0), "disjoint height circle");
    check(near_eq(height_at_scene(s, {0.0, 0.0}), -10.0), "disjoint height capsule");
    check(near_eq(height_at_scene(s, {0.0, 15.0}), 0.0), "disjoint height between");

    Scene s2 = create_stock_scene(-100.0, -100.0, 100.0, 100.0);

    Circle overlap_circle;
    overlap_circle.center = {0.0, 10.0};
    overlap_circle.r = 12.0;

    Capsule overlap_capsule;
    overlap_capsule.a = {-50.0, 0.0};
    overlap_capsule.b = {50.0, 0.0};
    overlap_capsule.r = 5.0;

    bool added2 = add_circle_capsule_patch(
        s2,
        overlap_circle,
        overlap_capsule,
        -15.0
    );

    check(added2, "overlap mixed added");
    check(s2.edges.size() > 0, "overlap mixed edges exist");
    check(count_wall_height(s2, 15.0) == static_cast<int>(s2.edges.size()), "overlap mixed wall consistency");

    check(near_eq(height_at_scene(s2, {0.0, 20.0}), -15.0), "overlap height circle only");
    check(near_eq(height_at_scene(s2, {30.0, 0.0}), -15.0), "overlap height capsule only");
    check(near_eq(height_at_scene(s2, {0.0, 0.0}), -15.0), "overlap height overlap");
    check(near_eq(height_at_scene(s2, {80.0, 80.0}), 0.0), "overlap height outside");

    if (failures == 0) {
        printf("ALL TESTS PASS\n");
    } else {
        printf("FAILURES: %d\n", failures);
    }

    return failures;
}
