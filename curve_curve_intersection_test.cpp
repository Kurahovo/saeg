#include <cstdio>
#include <cmath>
#include <vector>
#include <algorithm>

struct Vec2 {
    double x;
    double y;
};

enum CurveType {
    CURVE_LINE,
    CURVE_ARC
};

struct Curve {
    CurveType type;

    Vec2 p1;
    Vec2 p2;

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

Vec2 sub(Vec2 a, Vec2 b) {
    return {a.x - b.x, a.y - b.y};
}

double dot(Vec2 a, Vec2 b) {
    return a.x * b.x + a.y * b.y;
}

double cross(Vec2 a, Vec2 b) {
    return a.x * b.y - a.y * b.x;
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

Curve make_line(Vec2 p1, Vec2 p2) {
    Curve c;

    c.type = CURVE_LINE;

    c.p1 = p1;
    c.p2 = p2;

    c.center = {0.0, 0.0};
    c.radius = 0.0;

    c.a0 = 0.0;
    c.a1 = 0.0;

    return c;
}

Curve make_arc_angles(Vec2 center, double radius, double a0, double a1) {
    Curve c;

    c.type = CURVE_ARC;

    c.center = center;
    c.radius = radius;

    c.a0 = norm_angle(a0);
    c.a1 = norm_angle(a1);

    c.p1 = point_at_angle(center, radius, c.a0);
    c.p2 = point_at_angle(center, radius, c.a1);

    return c;
}

Vec2 point_at_curve_param(const Curve& c, double u) {
    if (u < 0.0) u = 0.0;
    if (u > 1.0) u = 1.0;

    if (c.type == CURVE_LINE) {
        return {c.p1.x + (c.p2.x - c.p1.x) * u,
                c.p1.y + (c.p2.y - c.p1.y) * u};
    }

    double sw = sweep_ccw(c.a0, c.a1);

    double angle = norm_angle(c.a0 + sw * u);

    return point_at_angle(c.center, c.radius, angle);
}

bool point_on_curve(const Curve& c, Vec2 p, double& u_out) {
    if (c.type == CURVE_LINE) {
        Vec2 d = sub(c.p2, c.p1);

        double len2 = dot(d, d);

        if (len2 < 1e-12) {
            return false;
        }

        double t = dot(sub(p, c.p1), d) / len2;

        if (t < -1e-6 || t > 1.0 + 1e-6) {
            return false;
        }

        if (t < 0.0) t = 0.0;
        if (t > 1.0) t = 1.0;

        Vec2 projected = point_at_curve_param(c, t);

        if (!near_vec(projected, p)) {
            return false;
        }

        u_out = t;

        return true;
    }

    double d = dist(p, c.center);

    if (!near_eq(d, c.radius)) {
        return false;
    }

    double angle = std::atan2(p.y - c.center.y, p.x - c.center.x);

    double sw = sweep_ccw(c.a0, c.a1);

    double diff = norm_angle(angle - c.a0);

    if (near_eq(diff, TWO_PI)) {
        diff = 0.0;
    }

    if (diff > sw + 1e-6) {
        return false;
    }

    if (diff > sw) {
        diff = sw;
    }

    u_out = diff / sw;

    return true;
}

bool segment_intersection(Vec2 a, Vec2 b, Vec2 c, Vec2 d, Vec2& out) {
    Vec2 r = sub(b, a);
    Vec2 s = sub(d, c);

    double denom = cross(r, s);

    if (std::fabs(denom) < 1e-12) {
        return false;
    }

    Vec2 ac = sub(c, a);

    double t = cross(ac, s) / denom;
    double u = cross(ac, r) / denom;

    if (t < -1e-7 || t > 1.0 + 1e-7) {
        return false;
    }

    if (u < -1e-7 || u > 1.0 + 1e-7) {
        return false;
    }

    if (t < 0.0) t = 0.0;
    if (t > 1.0) t = 1.0;

    out.x = a.x + r.x * t;
    out.y = a.y + r.y * t;

    return true;
}

bool segment_circle_intersections(Vec2 a, Vec2 b, Vec2 c, double r, std::vector<Vec2>& out) {
    Vec2 ab = sub(b, a);

    double len2 = dot(ab, ab);

    if (len2 < 1e-12) {
        if (near_eq(dist(a, c), r)) {
            out.push_back(a);
            return true;
        }

        return false;
    }

    Vec2 ac = sub(c, a);

    double t = dot(ac, ab) / len2;

    Vec2 closest;
    closest.x = a.x + ab.x * t;
    closest.y = a.y + ab.y * t;

    double dist2 = dot(sub(closest, c), sub(closest, c));

    double r2 = r * r;

    if (dist2 > r2 + 1e-7) {
        return false;
    }

    double diff = r2 - dist2;

    if (diff < 0.0) {
        diff = 0.0;
    }

    double offset = std::sqrt(diff);
    double len = std::sqrt(len2);

    double dt = offset / len;

    double t1 = t - dt;
    double t2 = t + dt;

    auto add_point = [&](double tt) {
        if (tt < -1e-7 || tt > 1.0 + 1e-7) {
            return;
        }

        if (tt < 0.0) tt = 0.0;
        if (tt > 1.0) tt = 1.0;

        Vec2 p;
        p.x = a.x + ab.x * tt;
        p.y = a.y + ab.y * tt;

        out.push_back(p);
    };

    if (std::fabs(t1 - t2) <= 1e-7) {
        add_point(t1);
    } else {
        add_point(t1);
        add_point(t2);
    }

    return !out.empty();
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

bool intersect_curve_curve(const Curve& a, const Curve& b, std::vector<double>& params_a) {
    params_a.clear();

    std::vector<Vec2> points;

    if (a.type == CURVE_LINE && b.type == CURVE_LINE) {
        Vec2 p;

        if (!segment_intersection(a.p1, a.p2, b.p1, b.p2, p)) {
            return false;
        }

        points.push_back(p);
    } else if (a.type == CURVE_LINE && b.type == CURVE_ARC) {
        if (!segment_circle_intersections(a.p1, a.p2, b.center, b.radius, points)) {
            return false;
        }
    } else if (a.type == CURVE_ARC && b.type == CURVE_LINE) {
        if (!segment_circle_intersections(b.p1, b.p2, a.center, a.radius, points)) {
            return false;
        }
    } else {
        Vec2 p0;
        Vec2 p1;

        if (!circle_intersections(a.center, a.radius, b.center, b.radius, p0, p1)) {
            return false;
        }

        points.push_back(p0);
        points.push_back(p1);
    }

    for (const auto& p : points) {
        double ua = 0.0;
        double ub = 0.0;

        if (point_on_curve(a, p, ua) && point_on_curve(b, p, ub)) {
            params_a.push_back(ua);
        }
    }

    std::sort(params_a.begin(), params_a.end());

    std::vector<double> clean;

    for (double p : params_a) {
        if (clean.empty() || std::fabs(p - clean.back()) > 1e-7) {
            clean.push_back(p);
        }
    }

    params_a = clean;

    return !params_a.empty();
}

bool has_param_near(const std::vector<double>& params, double expected) {
    for (double p : params) {
        if (near_eq(p, expected)) {
            return true;
        }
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
