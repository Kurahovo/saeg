#include <cstdio>
#include <cmath>
#include <vector>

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
    return std::fabs(a - b) <= 1e-7;
}

bool near_vec(Vec2 a, Vec2 b) {
    return near_eq(a.x, b.x) && near_eq(a.y, b.y);
}

double dist(Vec2 a, Vec2 b) {
    double dx = b.x - a.x;
    double dy = b.y - a.y;

    return std::sqrt(dx * dx + dy * dy);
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

Arc make_arc_ccw(Vec2 center, double radius, Vec2 start, Vec2 end) {
    Arc arc;

    arc.center = center;
    arc.radius = radius;

    arc.a0 = std::atan2(start.y - center.y, start.x - center.x);
    arc.a1 = std::atan2(end.y - center.y, end.x - center.x);

    return arc;
}

bool circle_intersections(Vec2 c0, double r0, Vec2 c1, double r1, Vec2& p0, Vec2& p1) {
    double d = dist(c0, c1);

    if (d > r0 + r1 + 1e-9) {
        return false;
    }

    if (d < std::fabs(r0 - r1) - 1e-9) {
        return false;
    }

    if (d < 1e-12) {
        return false;
    }

    double a = (r0 * r0 - r1 * r1 + d * d) / (2.0 * d);

    double h2 = r0 * r0 - a * a;

    if (h2 < 0.0) {
        h2 = 0.0;
    }

    double h = std::sqrt(h2);

    Vec2 dir;
    dir.x = (c1.x - c0.x) / d;
    dir.y = (c1.y - c0.y) / d;

    Vec2 pm;
    pm.x = c0.x + dir.x * a;
    pm.y = c0.y + dir.y * a;

    Vec2 perp;
    perp.x = -dir.y;
    perp.y = dir.x;

    p0.x = pm.x + perp.x * h;
    p0.y = pm.y + perp.y * h;

    p1.x = pm.x - perp.x * h;
    p1.y = pm.y - perp.y * h;

    return true;
}

bool point_inside_circle(Vec2 p, Vec2 c, double r) {
    return dist(p, c) <= r + 1e-7;
}

bool arc_mid_outside_circle(const Arc& arc, Vec2 other_center, double other_radius) {
    Vec2 m = arc_mid(arc);

    return dist(m, other_center) > other_radius + 1e-7;
}

bool circle_union_boundary(Vec2 c0, double r0, Vec2 c1, double r1, std::vector<Arc>& out) {
    Vec2 p0;
    Vec2 p1;

    if (!circle_intersections(c0, r0, c1, r1, p0, p1)) {
        return false;
    }

    Arc a0 = make_arc_ccw(c0, r0, p0, p1);
    Arc a1 = make_arc_ccw(c1, r1, p1, p0);

    if (arc_mid_outside_circle(a0, c1, r1) &&
        arc_mid_outside_circle(a1, c0, r0)) {
        out.push_back(a0);
        out.push_back(a1);
        return true;
    }

    Arc b0 = make_arc_ccw(c0, r0, p1, p0);
    Arc b1 = make_arc_ccw(c1, r1, p0, p1);

    if (arc_mid_outside_circle(b0, c1, r1) &&
        arc_mid_outside_circle(b1, c0, r0)) {
        out.push_back(b0);
        out.push_back(b1);
        return true;
    }

    return false;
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
    Vec2 c0{0.0, 0.0};
    Vec2 c1{10.0, 0.0};

    double r0 = 10.0;
    double r1 = 10.0;

    Vec2 p0;
    Vec2 p1;

    bool has_inter = circle_intersections(c0, r0, c1, r1, p0, p1);

    check(has_inter, "intersection exists");
    check(!near_vec(p0, p1), "intersection points distinct");

    std::vector<Arc> arcs;

    bool built = circle_union_boundary(c0, r0, c1, r1, arcs);

    check(built, "union boundary built");
    check(arcs.size() == 2, "union has 2 arcs");

    if (arcs.size() == 2) {
        check(near_vec(arc_end(arcs[0]), arc_start(arcs[1])), "union loop joint 0");
        check(near_vec(arc_end(arcs[1]), arc_start(arcs[0])), "union loop joint 1");

        check(arc_mid_outside_circle(arcs[0], c1, r1), "arc 0 mid outside circle 1");
        check(arc_mid_outside_circle(arcs[1], c0, r0), "arc 1 mid outside circle 0");

        Vec2 s0 = arc_start(arcs[0]);

        check(near_eq(dist(s0, c0), r0), "start 0 on circle 0");
        check(near_eq(dist(s0, c1), r1), "start 0 on circle 1");

        Vec2 e0 = arc_end(arcs[0]);

        check(near_eq(dist(e0, c0), r0), "end 0 on circle 0");
        check(near_eq(dist(e0, c1), r1), "end 0 on circle 1");

        check(sweep_ccw(arcs[0].a0, arcs[0].a1) > 1e-6, "arc 0 sweep positive");
        check(sweep_ccw(arcs[1].a0, arcs[1].a1) > 1e-6, "arc 1 sweep positive");
    }

    if (failures == 0) {
        printf("ALL TESTS PASS\n");
    } else {
        printf("FAILURES: %d\n", failures);
    }

    return failures;
}
