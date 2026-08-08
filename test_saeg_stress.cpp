#include <cstdio>
#include <vector>
#include <chrono>

#include "core/saeg_report.hpp"

using namespace saeg;

static double now_ms() {
    using namespace std::chrono;
    return duration<double, std::milli>(
        steady_clock::now().time_since_epoch()).count();
}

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
    int rows = 1000;

    std::vector<Vec2> path;
    path.push_back({0.0, 0.0});

    for (int r = 0; r < rows; ++r) {
        double y = r * 4.0;

        if (r % 2 == 0) {
            path.push_back({100.0, y});
        } else {
            path.push_back({0.0, y});
        }

        if (r + 1 < rows) {
            double x = (r % 2 == 0) ? 100.0 : 0.0;
            path.push_back({x, (r + 1) * 4.0});
        }
    }

    Scene s = create_stock_scene(-20.0, -20.0, 120.0, rows * 4.0 + 20.0);

    double t0 = now_ms();
    bool ok = apply_depth_path_operation(s, path, 2.0, -5.0);
    double t1 = now_ms();

    printf("rows=%d capsules=%d time=%.1f ms edges=%d\n",
           rows,
           static_cast<int>(path.size() - 1),
           t1 - t0,
           static_cast<int>(s.edges.size()));

    check(ok, "stress applied");
    check(t1 - t0 < 2000.0, "stress under 2s");

    check(near_eq(height_at_scene(s, {50.0, 1.0}), -5.0), "stress height");

    if (failures == 0) {
        printf("ALL TESTS PASS\n");
    } else {
        printf("FAILURES: %d\n", failures);
    }

    return failures;
}
