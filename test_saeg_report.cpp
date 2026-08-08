#include <cstdio>
#include <vector>
#include <cmath>

#include "core/saeg_report.hpp"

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
    Scene s = create_stock_scene(-20.0, -20.0, 100.0, 20.0);

    std::vector<Vec2> path;
    path.push_back({0.0, 0.0});
    path.push_back({80.0, 0.0});

    apply_depth_path_operation(s, path, 5.0, -10.0);

    Report r = make_report(s, 0.25);

    double expect_area = 80.0 * 10.0 + PI * 25.0;

    check(std::fabs(r.removed_area - expect_area) / expect_area < 0.03, "area");
    check(std::fabs(r.volume - expect_area * 10.0) / (expect_area * 10.0) < 0.03, "volume");
    check(r.min_z == -10.0, "min_z");
    check(r.has_cut, "has cut");
    check(r.bbox_x0 < 0.0 && r.bbox_x1 > 80.0, "bbox x");

    if (failures == 0) {
        printf("ALL TESTS PASS\n");
    } else {
        printf("FAILURES: %d\n", failures);
    }

    return failures;
}
