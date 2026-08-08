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
    points.push_back({10.0, 0.0});
    points.push_back({10.0, 10.0});

    std::vector<Capsule> polyline_capsules = polyline_to_capsules(points, 5.0);

    check(polyline_capsules.size() == 2, "polyline capsules count");

    std::vector<Capsule> path;

    Capsule cap1;
    cap1.a = {0.0, 0.0};
    cap1.b = {30.0, 0.0};
    cap1.r = 5.0;

    Capsule cap2;
    cap2.a = {25.0, 5.0};
    cap2.b = {55.0, 5.0};
    cap2.r = 5.0;

    Capsule cap3;
    cap3.a = {50.0, 0.0};
    cap3.b = {80.0, 0.0};
    cap3.r = 5.0;

    path.push_back(cap1);
    path.push_back(cap2);
    path.push_back(cap3);

    std::vector<std::vector<Curve>> loops = build_capsule_union_region(path);

    check(loops.size() == 1, "path region loops");

    if (!loops.empty()) {
        check(curves_closed(loops[0]), "path region loop closed");
    }

    Scene s = create_stock_scene(-100.0, -100.0, 200.0, 200.0);

    bool added = add_capsule_region_patch(s, path, -12.0);

    check(added, "path scene added");
    check(s.patches.size() == 2, "path patches");
    check(s.edges.size() > 0, "path edges exist");
    check(count_wall_height(s, 12.0) == static_cast<int>(s.edges.size()), "path wall consistency");

    check(near_eq(height_at_scene(s, {10.0, 0.0}), -12.0), "height cap1");
    check(near_eq(height_at_scene(s, {40.0, 5.0}), -12.0), "height cap2");
    check(near_eq(height_at_scene(s, {70.0, 0.0}), -12.0), "height cap3");
    check(near_eq(height_at_scene(s, {40.0, -20.0}), 0.0), "height outside");

    if (failures == 0) {
        printf("ALL TESTS PASS\n");
    } else {
        printf("FAILURES: %d\n", failures);
    }

    return failures;
}
