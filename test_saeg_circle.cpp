#include <cstdio>
#include <vector>

#include "core/saeg_circle.hpp"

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
    Circle circle;

    circle.center = {0.0, 0.0};
    circle.r = 5.0;

    check(inside_circle({0.0, 0.0}, circle), "inside circle center");
    check(inside_circle({4.9, 0.0}, circle), "inside circle near edge");
    check(!inside_circle({5.1, 0.0}, circle), "outside circle");

    std::vector<Curve> boundary = make_circle_curves(circle);

    check(boundary.size() == 2, "circle boundary count");
    check(curves_closed(boundary), "circle boundary closed");

    Curve vertical = make_line({0.0, -10.0}, {0.0, 10.0});

    std::vector<Curve> outside_line = trim_curve_against_circle(vertical, circle, true);
    std::vector<Curve> inside_line = trim_curve_against_circle(vertical, circle, false);

    check(outside_line.size() == 2, "line outside count");
    check(inside_line.size() == 1, "line inside count");

    if (outside_line.size() == 2) {
        check(near_vec(curve_end(outside_line[0]), {0.0, -5.0}), "line outside first end");
        check(near_vec(curve_start(outside_line[1]), {0.0, 5.0}), "line outside second start");
    }

    if (inside_line.size() == 1) {
        check(near_vec(curve_start(inside_line[0]), {0.0, -5.0}), "line inside start");
        check(near_vec(curve_end(inside_line[0]), {0.0, 5.0}), "line inside end");
    }

    Curve far_line = make_line({20.0, -10.0}, {20.0, 10.0});

    std::vector<Curve> far_outside = trim_curve_against_circle(far_line, circle, true);
    std::vector<Curve> far_inside = trim_curve_against_circle(far_line, circle, false);

    check(far_outside.size() == 1, "far line outside count");
    check(far_inside.empty(), "far line inside empty");

    if (failures == 0) {
        printf("ALL TESTS PASS\n");
    } else {
        printf("FAILURES: %d\n", failures);
    }

    return failures;
}
