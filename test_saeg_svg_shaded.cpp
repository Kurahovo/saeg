#include <cstdio>
#include <vector>

#include "core/saeg_operation.hpp"
#include "core/saeg_hole.hpp"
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

    apply_path_operation(s, path1, 5.0, -10.0);

    std::vector<Vec2> path2;
    path2.push_back({0.0, -40.0});
    path2.push_back({0.0, 40.0});

    apply_path_operation(s, path2, 5.0, -20.0);

    Circle hole;
    hole.center = {20.0, 20.0};
    hole.r = 8.0;

    add_circle_hole(s, hole, -30.0);

    bool written = write_scene_svg_shaded(s, "saeg_shaded.svg");

    check(written, "shaded svg written");

    if (written) {
        printf("SVG file: saeg_shaded.svg\n");
    }

    if (failures == 0) {
        printf("ALL TESTS PASS\n");
    } else {
        printf("FAILURES: %d\n", failures);
    }

    return failures;
}
