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

    std::vector<Vec2> path1;
    path1.push_back({-40.0, 0.0});
    path1.push_back({40.0, 0.0});

    bool op1 = apply_depth_path_operation(s, path1, 5.0, -10.0);

    check(op1, "shallow op applied");

    std::vector<Vec2> path2;
    path2.push_back({0.0, -40.0});
    path2.push_back({0.0, 40.0});

    bool op2 = apply_depth_path_operation(s, path2, 5.0, -30.0);

    check(op2, "deep op applied");

    check(s.patches.size() == 3, "patches count");
    check(s.edges.size() == 14, "edges count");

    check(count_wall_height(s, 10.0) == 6, "shallow top walls");
    check(count_wall_height(s, 30.0) == 6, "deep top walls");
    check(count_wall_height(s, 20.0) == 2, "internal walls");

    check(near_eq(height_at_scene(s, {30.0, 0.0}), -10.0), "shallow only height");
    check(near_eq(height_at_scene(s, {0.0, 30.0}), -30.0), "deep only height");
    check(near_eq(height_at_scene(s, {0.0, 0.0}), -30.0), "overlap height");
    check(near_eq(height_at_scene(s, {50.0, 50.0}), 0.0), "outside height");

    bool written = write_scene_svg_shaded(s, "saeg_depth.svg");

    check(written, "depth svg written");

    if (failures == 0) {
        printf("ALL TESTS PASS\n");
    } else {
        printf("FAILURES: %d\n", failures);
    }

    return failures;
}
