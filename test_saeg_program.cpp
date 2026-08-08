#include <cstdio>
#include <vector>

#include "core/saeg_program.hpp"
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

    std::vector<Operation> program;

    std::vector<Vec2> pocket;
    pocket.push_back({-40.0, 0.0});
    pocket.push_back({40.0, 0.0});

    program.push_back(make_path_op(pocket, 5.0, -10.0));

    Circle hole;
    hole.center = {20.0, 0.0};
    hole.r = 4.0;

    program.push_back(make_hole_op(hole, -25.0));

    std::vector<Vec2> cross;
    cross.push_back({0.0, -40.0});
    cross.push_back({0.0, 40.0});

    program.push_back(make_path_op(cross, 5.0, -20.0));

    bool ok = run_program(s, program);

    check(ok, "program ran");
    check(s.regions.size() == 3, "regions count");

    check(near_eq(height_at_scene(s, {-20.0, 0.0}), -10.0), "pocket height");
    check(near_eq(height_at_scene(s, {20.0, 0.0}), -25.0), "hole height");
    check(near_eq(height_at_scene(s, {0.0, 20.0}), -20.0), "cross height");
    check(near_eq(height_at_scene(s, {0.0, 0.0}), -20.0), "overlap height");

    Grid g = build_grid(s, 10.0);

    check(near_eq(height_at_grid(s, g, {20.0, 0.0}), -25.0), "grid hole height");

    bool written = write_scene_svg_shaded(s, "saeg_program.svg");

    check(written, "program svg written");

    if (failures == 0) {
        printf("ALL TESTS PASS\n");
    } else {
        printf("FAILURES: %d\n", failures);
    }

    return failures;
}
