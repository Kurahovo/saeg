#include <cstdio>
#include <vector>

#include "core/saeg_depth_region.hpp"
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

    Circle big_hole;
    big_hole.center = {0.0, 0.0};
    big_hole.r = 8.0;

    bool hole1 = apply_hole_operation(s, big_hole, -30.0);

    check(hole1, "deep hole applied");

    std::vector<Vec2> path;
    path.push_back({-40.0, 0.0});
    path.push_back({40.0, 0.0});

    bool pocket = apply_depth_path_operation(s, path, 5.0, -10.0);

    check(pocket, "shallow pocket applied");

    check(s.edges.size() == 8, "edges after pocket");
    check(count_wall_height(s, 10.0) == 6, "pocket top walls");
    check(count_wall_height(s, 30.0) == 2, "hole top walls");

    Circle small_hole;
    small_hole.center = {25.0, 0.0};
    small_hole.r = 3.0;

    bool hole2 = apply_hole_operation(s, small_hole, -25.0);

    check(hole2, "small hole applied");

    check(s.edges.size() == 10, "edges total");
    check(count_wall_height(s, 15.0) == 2, "small hole internal walls");

    check(near_eq(height_at_scene(s, {0.0, 0.0}), -30.0), "big hole height");
    check(near_eq(height_at_scene(s, {25.0, 0.0}), -25.0), "small hole height");
    check(near_eq(height_at_scene(s, {30.0, 0.0}), -10.0), "pocket height");
    check(near_eq(height_at_scene(s, {0.0, 40.0}), 0.0), "outside height");

    bool written = write_scene_svg_shaded(s, "saeg_holes.svg");

    check(written, "holes svg written");

    if (failures == 0) {
        printf("ALL TESTS PASS\n");
    } else {
        printf("FAILURES: %d\n", failures);
    }

    return failures;
}
