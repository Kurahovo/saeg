#include <cstdio>
#include <vector>

#include "core/saeg_operation.hpp"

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

    bool op1 = apply_path_operation(s, path1, 5.0, -10.0);

    check(op1, "operation 1 applied");
    check(s.patches.size() == 2, "patches after op1");

    std::vector<Vec2> path2;
    path2.push_back({0.0, -40.0});
    path2.push_back({0.0, 40.0});

    bool op2 = apply_path_operation(s, path2, 5.0, -20.0);

    check(op2, "operation 2 applied");
    check(s.patches.size() == 3, "patches after op2");

    check(near_eq(height_at_scene(s, {20.0, 0.0}), -10.0), "height path1 only");
    check(near_eq(height_at_scene(s, {0.0, 20.0}), -20.0), "height path2 only");
    check(near_eq(height_at_scene(s, {0.0, 0.0}), -20.0), "height overlap");
    check(near_eq(height_at_scene(s, {50.0, 50.0}), 0.0), "height outside");

    if (failures == 0) {
        printf("ALL TESTS PASS\n");
    } else {
        printf("FAILURES: %d\n", failures);
    }

    return failures;
}
