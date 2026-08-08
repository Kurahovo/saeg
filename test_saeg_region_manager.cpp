#include <cstdio>
#include <vector>

#include "core/saeg_region_manager.hpp"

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

    std::vector<Vec2> path1;
    path1.push_back({-40.0, 0.0});
    path1.push_back({40.0, 0.0});

    bool op1 = apply_managed_path_operation(s, path1, 5.0, -10.0);

    check(op1, "managed op1");
    check(s.patches.size() == 2, "managed patches after op1");
    check(s.regions.size() == 1, "managed regions after op1");

    std::vector<Vec2> path2;
    path2.push_back({0.0, -40.0});
    path2.push_back({0.0, 40.0});

    bool op2 = apply_managed_path_operation(s, path2, 5.0, -10.0);

    check(op2, "managed op2 same depth");
    check(s.patches.size() == 2, "managed patches after same depth");
    check(s.regions.size() == 1, "managed regions after same depth");

    if (!s.regions.empty()) {
        check(s.regions[0].capsules.size() == 2, "managed capsules count");
    }

    check(s.edges.size() == 12, "managed edges crossing");
    check(count_wall_height(s, 10.0) == 12, "managed wall consistency");

    check(near_eq(height_at_scene(s, {0.0, 0.0}), -10.0), "managed height overlap");
    check(near_eq(height_at_scene(s, {30.0, 0.0}), -10.0), "managed height arm");

    std::vector<Vec2> path3;
    path3.push_back({20.0, -40.0});
    path3.push_back({20.0, 40.0});

    bool op3 = apply_managed_path_operation(s, path3, 5.0, -20.0);

    check(op3, "managed op3 deeper");
    check(s.patches.size() == 3, "managed patches after deeper");
    check(s.regions.size() == 2, "managed regions after deeper");

    check(near_eq(height_at_scene(s, {20.0, 0.0}), -20.0), "managed deeper height");

    if (failures == 0) {
        printf("ALL TESTS PASS\n");
    } else {
        printf("FAILURES: %d\n", failures);
    }

    return failures;
}
