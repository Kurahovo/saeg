#include <cstdio>
#include <cmath>
#include <vector>

#include "core/saeg_intersect.hpp"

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

bool has_param_near(const std::vector<double>& params, double expected) {
    for (double p : params) {
        if (near_eq(p, expected)) {
            return true;
        }
    }

    return false;
}

int main() {
    std::vector<double> params;

    Curve line_a = make_line({0.0, 0.0}, {10.0, 10.0});
    Curve line_b = make_line({0.0, 10.0}, {10.0, 0.0});

    bool hit1 = intersect_curve_curve(line_a, line_b, params);

    check(hit1, "line-line intersection exists");
    check(params.size() == 1, "line-line count");
    check(has_param_near(params, 0.5), "line-line param");

    Curve line_c = make_line({0.0, 1.0}, {10.0, 1.0});
    Curve arc_top = make_arc_angles({5.0, 0.0}, 2.0, 0.0, PI);

    bool hit2 = intersect_curve_curve(line_c, arc_top, params);

    double e = std::sqrt(3.0);
    double t1 = (5.0 - e) / 10.0;
    double t2 = (5.0 + e) / 10.0;

    check(hit2, "line-arc intersection exists");
    check(params.size() == 2, "line-arc count");
    check(has_param_near(params, t1), "line-arc param 1");
    check(has_param_near(params, t2), "line-arc param 2");

    bool hit3 = intersect_curve_curve(arc_top, line_c, params);

    check(hit3, "arc-line intersection exists");
    check(params.size() == 2, "arc-line count");
    check(has_param_near(params, 1.0 / 6.0), "arc-line param 1");
    check(has_param_near(params, 5.0 / 6.0), "arc-line param 2");

    Curve big_arc = make_arc_angles({0.0, 0.0}, 10.0, 0.0, PI);
    Curve other_arc = make_arc_angles({10.0, 0.0}, 10.0, PI / 2.0, 3.0 * PI / 2.0);

    bool hit4 = intersect_curve_curve(big_arc, other_arc, params);

    check(hit4, "arc-arc intersection exists");
    check(params.size() == 1, "arc-arc count");
    check(has_param_near(params, 1.0 / 3.0), "arc-arc param");

    if (failures == 0) {
        printf("ALL TESTS PASS\n");
    } else {
        printf("FAILURES: %d\n", failures);
    }

    return failures;
}
