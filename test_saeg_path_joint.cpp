#include <cstdio>
#include <vector>

#include "core/saeg_path.hpp"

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
    std::vector<Vec2> points;

    points.push_back({0.0, 0.0});
    points.push_back({30.0, 0.0});
    points.push_back({30.0, 30.0});

    std::vector<Capsule> caps = polyline_to_capsules_extended(points, 5.0, 1.0);

    check(caps.size() == 2, "joint path capsules count");

    std::vector<std::vector<Curve>> loops = build_capsule_union_region(caps);

    check(loops.size() == 1, "joint path loops");

    if (!loops.empty()) {
        check(curves_closed(loops[0]), "joint path loop closed");
    }

    Scene s = create_stock_scene(-100.0, -100.0, 200.0, 200.0);

    bool added = add_capsule_region_patch(s, caps, -18.0);

    check(added, "joint path scene added");
    check(s.patches.size() == 2, "joint path patches");
    check(s.edges.size() > 0, "joint path edges exist");
    check(count_wall_height(s, 18.0) == static_cast<int>(s.edges.size()), "joint path wall consistency");

    check(near_eq(height_at_scene(s, {10.0, 0.0}), -18.0), "joint height first arm");
    check(near_eq(height_at_scene(s, {30.0, 20.0}), -18.0), "joint height second arm");
    check(near_eq(height_at_scene(s, {30.0, 0.0}), -18.0), "joint height corner");
    check(near_eq(height_at_scene(s, {10.0, 20.0}), 0.0), "joint height outside");

    if (failures == 0) {
        printf("ALL TESTS PASS\n");
    } else {
        printf("FAILURES: %d\n", failures);
    }

    return failures;
}
