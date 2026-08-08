#include <cstdio>
#include <vector>

#include "core/saeg_trim.hpp"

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
    Capsule cap;

    cap.a = {0.0, 0.0};
    cap.b = {10.0, 0.0};
    cap.r = 2.0;

    Curve vertical = make_line({5.0, -10.0}, {5.0, 10.0});

    std::vector<Curve> outside_line = trim_curve_against_capsule(vertical, cap, true);
    std::vector<Curve> inside_line = trim_curve_against_capsule(vertical, cap, false);

    check(outside_line.size() == 2, "line outside count");
    check(inside_line.size() == 1, "line inside count");

    if (outside_line.size() == 2) {
        check(near_vec(curve_end(outside_line[0]), {5.0, -2.0}), "line outside first end");
        check(near_vec(curve_start(outside_line[1]), {5.0, 2.0}), "line outside second start");
    }

    if (inside_line.size() == 1) {
        check(near_vec(curve_start(inside_line[0]), {5.0, -2.0}), "line inside start");
        check(near_vec(curve_end(inside_line[0]), {5.0, 2.0}), "line inside end");
    }

    Curve far_line = make_line({20.0, -10.0}, {20.0, 10.0});

    std::vector<Curve> far_outside = trim_curve_against_capsule(far_line, cap, true);
    std::vector<Curve> far_inside = trim_curve_against_capsule(far_line, cap, false);

    check(far_outside.size() == 1, "far line outside count");
    check(far_inside.empty(), "far line inside empty");

    Curve arc = make_arc_angles({5.0, 0.0}, 5.0, 0.0, PI);

    std::vector<Curve> outside_arc = trim_curve_against_capsule(arc, cap, true);
    std::vector<Curve> inside_arc = trim_curve_against_capsule(arc, cap, false);

    check(outside_arc.size() == 1, "arc outside count");
    check(inside_arc.size() == 2, "arc inside count");

    if (!outside_arc.empty()) {
        Vec2 mid = point_at_curve_param(outside_arc[0], 0.5);

        check(near_vec(mid, {5.0, 5.0}), "arc outside midpoint");
    }

    if (inside_arc.size() == 2) {
        Vec2 mid0 = point_at_curve_param(inside_arc[0], 0.5);
        Vec2 mid1 = point_at_curve_param(inside_arc[1], 0.5);

        check(inside_capsule(mid0, cap), "arc inside first midpoint");
        check(inside_capsule(mid1, cap), "arc inside second midpoint");
    }

    if (failures == 0) {
        printf("ALL TESTS PASS\n");
    } else {
        printf("FAILURES: %d\n", failures);
    }

    return failures;
}
