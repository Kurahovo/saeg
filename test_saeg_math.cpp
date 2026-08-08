#include <cstdio>
#include "core/saeg_math.hpp"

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
    using namespace saeg;

    check(near_eq(norm_angle(-PI / 2.0), 3.0 * PI / 2.0), "norm negative angle");
    check(near_eq(norm_angle(TWO_PI), 0.0), "norm full angle");

    check(near_eq(sweep_ccw(0.0, PI), PI), "sweep simple");
    check(near_eq(sweep_ccw(3.0 * PI / 2.0, PI / 2.0), PI), "sweep wrapped");
    check(near_eq(sweep_ccw(0.0, TWO_PI), TWO_PI), "sweep full circle");

    Vec2 p1 = point_at_angle({0.0, 0.0}, 1.0, PI / 2.0);

    check(near_vec(p1, {0.0, 1.0}), "point at 90 degrees");

    Vec2 p2 = point_at_angle({0.0, 0.0}, 1.0, 3.0 * PI / 2.0);

    check(near_vec(p2, {0.0, -1.0}), "point at 270 degrees");

    Vec2 a{1.0, 2.0};
    Vec2 b{4.0, 6.0};

    check(near_eq(dist(a, b), 5.0), "distance 3-4-5");
    check(near_eq(dot({1.0, 0.0}, {0.0, 1.0}), 0.0), "dot perpendicular");
    check(near_eq(cross({1.0, 0.0}, {0.0, 1.0}), 1.0), "cross unit");

    if (failures == 0) {
        printf("ALL TESTS PASS\n");
    } else {
        printf("FAILURES: %d\n", failures);
    }

    return failures;
}
