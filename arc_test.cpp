#include <cstdio>
#include <cmath>

struct Vec2 {
    double x;
    double y;
};

struct Arc {
    Vec2 center;
    double radius;
    double a0;
    double a1;
};

const double PI = std::acos(-1.0);
const double TWO_PI = 2.0 * PI;

bool near_eq(double a, double b) {
    return std::fabs(a - b) <= 1e-9;
}

bool near_vec(Vec2 a, Vec2 b) {
    return near_eq(a.x, b.x) && near_eq(a.y, b.y);
}

double norm_angle(double a) {
    a = std::fmod(a, TWO_PI);

    if (a < 0.0) {
        a += TWO_PI;
    }

    return a;
}

double sweep_ccw(double a0, double a1) {
    a0 = norm_angle(a0);
    a1 = norm_angle(a1);

    if (near_eq(a0, a1)) {
        return TWO_PI;
    }

    if (a1 > a0) {
        return a1 - a0;
    }

    return TWO_PI - (a0 - a1);
}

Vec2 point_at_angle(Vec2 center, double radius, double angle) {
    angle = norm_angle(angle);

    return {center.x + radius * std::cos(angle),
            center.y + radius * std::sin(angle)};
}

Vec2 arc_start(const Arc& arc) {
    return point_at_angle(arc.center, arc.radius, arc.a0);
}

Vec2 arc_end(const Arc& arc) {
    return point_at_angle(arc.center, arc.radius, arc.a1);
}

double arc_mid_angle(const Arc& arc) {
    double sw = sweep_ccw(arc.a0, arc.a1);

    return norm_angle(arc.a0 + sw * 0.5);
}

Vec2 arc_mid(const Arc& arc) {
    return point_at_angle(arc.center, arc.radius, arc_mid_angle(arc));
}

bool angle_on_arc_ccw(const Arc& arc, double angle) {
    double a0 = norm_angle(arc.a0);
    double a1 = norm_angle(arc.a1);
    double ang = norm_angle(angle);

    double sw = sweep_ccw(a0, a1);

    if (near_eq(sw, TWO_PI)) {
        return true;
    }

    if (a0 < a1) {
        return ang >= a0 - 1e-9 && ang <= a1 + 1e-9;
    }

    return ang >= a0 - 1e-9 || ang <= a1 + 1e-9;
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
    Vec2 c{0.0, 0.0};

    Arc top_half;
    top_half.center = c;
    top_half.radius = 1.0;
    top_half.a0 = 0.0;
    top_half.a1 = PI;

    check(near_vec(arc_start(top_half), {1.0, 0.0}), "top arc start");
    check(near_vec(arc_end(top_half), {-1.0, 0.0}), "top arc end");
    check(near_vec(arc_mid(top_half), {0.0, 1.0}), "top arc mid");

    Arc wrapped;
    wrapped.center = c;
    wrapped.radius = 1.0;
    wrapped.a0 = 3.0 * PI / 2.0;
    wrapped.a1 = PI / 2.0;

    check(near_vec(arc_start(wrapped), {0.0, -1.0}), "wrapped arc start");
    check(near_vec(arc_end(wrapped), {0.0, 1.0}), "wrapped arc end");
    check(near_vec(arc_mid(wrapped), {1.0, 0.0}), "wrapped arc mid");

    check(angle_on_arc_ccw(top_half, PI / 2.0), "angle on top arc");
    check(!angle_on_arc_ccw(top_half, 3.0 * PI / 2.0), "angle not on top arc");

    check(angle_on_arc_ccw(wrapped, 0.0), "angle on wrapped arc");
    check(!angle_on_arc_ccw(wrapped, PI), "angle not on wrapped arc");

    check(near_eq(sweep_ccw(0.0, PI), PI), "sweep simple");
    check(near_eq(sweep_ccw(3.0 * PI / 2.0, PI / 2.0), PI), "sweep wrapped");
    check(near_eq(sweep_ccw(0.0, TWO_PI), TWO_PI), "sweep full circle");

    Arc bottom_half;
    bottom_half.center = c;
    bottom_half.radius = 1.0;
    bottom_half.a0 = PI;
    bottom_half.a1 = 0.0;

    check(near_vec(arc_end(top_half), arc_start(bottom_half)), "circle joint 1");
    check(near_vec(arc_end(bottom_half), arc_start(top_half)), "circle joint 2");

    if (failures == 0) {
        printf("ALL TESTS PASS\n");
    } else {
        printf("FAILURES: %d\n", failures);
    }

    return failures;
}
