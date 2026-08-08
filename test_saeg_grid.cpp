#include <cstdio>
#include <vector>

#include "core/saeg_grid.hpp"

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

    std::vector<Vec2> path;
    path.push_back({-40.0, 0.0});
    path.push_back({40.0, 0.0});

    apply_depth_path_operation(s, path, 5.0, -10.0);

    Circle hole;
    hole.center = {20.0, 20.0};
    hole.r = 8.0;

    apply_hole_operation(s, hole, -25.0);

    Grid g = build_grid(s, 10.0);

    check(g.nx == 12, "grid nx");
    check(g.ny == 12, "grid ny");

    int mismatches = 0;

    for (double y = -55.0; y <= 55.0; y += 5.0) {
        for (double x = -55.0; x <= 55.0; x += 5.0) {
            Vec2 p{x, y};

            double a = height_at_scene(s, p);
            double b = height_at_grid(s, g, p);

            if (!near_eq(a, b)) {
                ++mismatches;
            }
        }
    }

    check(mismatches == 0, "grid matches scene height");

    if (failures == 0) {
        printf("ALL TESTS PASS\n");
    } else {
        printf("FAILURES: %d\n", failures);
    }

    return failures;
}
