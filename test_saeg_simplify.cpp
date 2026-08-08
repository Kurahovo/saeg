#include <cstdio>
#include <vector>

#include "core/saeg_depth_region.hpp"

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
    std::vector<Vec2> straight;
    straight.push_back({0.0, 0.0});
    straight.push_back({10.0, 0.0});
    straight.push_back({20.0, 0.0});
    straight.push_back({20.0, 10.0});

    std::vector<Vec2> simplified = simplify_polyline(straight);

    check(simplified.size() == 3, "collinear point removed");

    std::vector<Capsule> caps = polyline_to_capsules(straight, 5.0);

    check(caps.size() == 2, "capsules reduced");

    std::vector<Vec2> corner;
    corner.push_back({0.0, 0.0});
    corner.push_back({10.0, 0.0});
    corner.push_back({10.0, 10.0});

    std::vector<Vec2> corner_simplified = simplify_polyline(corner);

    check(corner_simplified.size() == 3, "corner preserved");

    Scene s1 = create_stock_scene(-50.0, -50.0, 50.0, 50.0);
    Scene s2 = create_stock_scene(-50.0, -50.0, 50.0, 50.0);

    apply_depth_path_operation(s1, straight, 5.0, -10.0);
    apply_depth_path_operation(s2, corner, 5.0, -10.0);

    check(near_eq(height_at_scene(s1, {5.0, 0.0}), -10.0), "simplified height ok");
    check(near_eq(height_at_scene(s2, {10.0, 5.0}), -10.0), "corner height ok");

    if (failures == 0) {
        printf("ALL TESTS PASS\n");
    } else {
        printf("FAILURES: %d\n", failures);
    }

    return failures;
}
