#include <cstdio>
#include <vector>

#include "core/saeg_capsule.hpp"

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
    Capsule cap;

    cap.a = {0.0, 0.0};
    cap.b = {10.0, 0.0};
    cap.r = 2.0;

    check(inside_capsule({5.0, 0.0}, cap), "inside capsule center");
    check(inside_capsule({5.0, 1.9}, cap), "inside capsule side");
    check(!inside_capsule({5.0, 2.1}, cap), "outside capsule");

    std::vector<Curve> boundary = make_capsule_curves(cap);

    check(boundary.size() == 4, "capsule boundary count");
    check(curves_closed(boundary), "capsule boundary closed");

    Curve vertical = make_line({5.0, -10.0}, {5.0, 10.0});

    std::vector<double> line_params = intersect_curve_capsule_boundary(vertical, cap);

    check(line_params.size() == 2, "line capsule intersection count");
    check(has_param_near(line_params, 0.4), "line capsule param 1");
    check(has_param_near(line_params, 0.6), "line capsule param 2");

    Curve arc = make_arc_angles({5.0, 0.0}, 5.0, 0.0, PI);

    std::vector<double> arc_params = intersect_curve_capsule_boundary(arc, cap);

    check(arc_params.size() == 2, "arc capsule intersection count");

    if (arc_params.size() == 2) {
        check(arc_params[0] < 0.5, "arc capsule param first half");
        check(arc_params[1] > 0.5, "arc capsule param second half");
    }

    if (failures == 0) {
        printf("ALL TESTS PASS\n");
    } else {
        printf("FAILURES: %d\n", failures);
    }

    return failures;
}
