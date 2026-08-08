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

Vec2 curve_start(const Curve& c) {
    if (c.type == CURVE_LINE) {
        return c.p1;
    }

    return point_at_angle(c.center, c.radius, c.a0);
}

Vec2 curve_end(const Curve& c) {
    if (c.type == CURVE_LINE) {
        return c.p2;
    }

    return point_at_angle(c.center, c.radius, c.a1);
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

std::vector<Curve> split_curve(const Curve& c, std::vector<double> params) {
    std::vector<double> all;

    all.push_back(0.0);
    all.push_back(1.0);

    for (double p : params) {
        if (p > 1e-7 && p < 1.0 - 1e-7) {
            all.push_back(p);
        }
    }

    std::sort(all.begin(), all.end());

    std::vector<double> clean;

    for (double p : all) {
        if (clean.empty() || std::fabs(p - clean.back()) > 1e-7) {
            clean.push_back(p);
        }
    }

    std::vector<Curve> out;

    for (std::size_t i = 0; i + 1 < clean.size(); ++i) {
        double u0 = clean[i];
        double u1 = clean[i + 1];

        if (u1 - u0 < 1e-7) {
            continue;
        }

        Vec2 s = point_at_curve_param(c, u0);
        Vec2 e = point_at_curve_param(c, u1);

        if (c.type == CURVE_LINE) {
            out.push_back(make_line(s, e));
        } else {
            double sw = sweep_ccw(c.a0, c.a1);

            double ang0 = norm_angle(c.a0 + sw * u0);
            double ang1 = norm_angle(c.a0 + sw * u1);

            out.push_back(make_arc_angles(c.center, c.radius, ang0, ang1));
        }
    }

    return out;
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

bool point_inside_circle(Vec2 p, Vec2 c, double r) {
    return dist(p, c) <= r + 1e-7;
}

bool intersect_curve_with_circle(const Curve& c, Vec2 center, double r, std::vector<double>& params) {
    params.clear();

    std::vector<Vec2> points;

    if (c.type == CURVE_LINE) {
        if (!segment_circle_intersections(c.p1, c.p2, center, r, points)) {
            return false;
        }
    } else {
        Vec2 q0;
        Vec2 q1;

        if (!circle_intersections(c.center, c.radius, center, r, q0, q1)) {
            return false;
        }

        points.push_back(q0);
        points.push_back(q1);
    }

    for (const auto& p : points) {
        double u = 0.0;

        if (point_on_curve(c, p, u)) {
            params.push_back(u);
        }
    }

    std::sort(params.begin(), params.end());

    std::vector<double> clean;

    for (double p : params) {
        if (clean.empty() || std::fabs(p - clean.back()) > 1e-7) {
            clean.push_back(p);
        }
    }

    params = clean;

    return !params.empty();
}

std::vector<Curve> trim_curve_against_circle(const Curve& c, Vec2 center, double r, bool keep_outside) {
    std::vector<double> params;

    intersect_curve_with_circle(c, center, r, params);

    std::vector<Curve> parts = split_curve(c, params);

    std::vector<Curve> out;

    for (const auto& part : parts) {
        Vec2 mid = point_at_curve_param(part, 0.5);

        bool inside = point_inside_circle(mid, center, r);

        if (keep_outside) {
            if (!inside) {
                out.push_back(part);
            }
        } else {
            if (inside) {
                out.push_back(part);
            }
        }
    }

    return out;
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
    Curve line = make_line({-10.0, 0.0}, {10.0, 0.0});

    Vec2 trim_center{0.0, 0.0};
    double trim_r = 2.0;

    std::vector<Curve> outside_line = trim_curve_against_circle(line, trim_center, trim_r, true);

    check(outside_line.size() == 2, "line trim outside count");

    if (outside_line.size() == 2) {
        check(near_vec(curve_end(outside_line[0]), {-2.0, 0.0}), "line outside first end");
        check(near_vec(curve_start(outside_line[1]), {2.0, 0.0}), "line outside second start");
    }

    std::vector<Curve> inside_line = trim_curve_against_circle(line, trim_center, trim_r, false);

    check(inside_line.size() == 1, "line trim inside count");

    if (inside_line.size() == 1) {
        check(near_vec(curve_start(inside_line[0]), {-2.0, 0.0}), "line inside start");
        check(near_vec(curve_end(inside_line[0]), {2.0, 0.0}), "line inside end");
    }

    Curve arc = make_arc_angles({0.0, 0.0}, 10.0, 0.0, PI);

    Vec2 other_center{10.0, 0.0};
    double other_r = 10.0;

    std::vector<Curve> outside_arc = trim_curve_against_circle(arc, other_center, other_r, true);

    check(outside_arc.size() == 1, "arc trim outside count");

    if (outside_arc.size() == 1) {
        Vec2 expected_start{5.0, std::sqrt(75.0)};

        check(near_vec(curve_start(outside_arc[0]), expected_start), "arc outside start");
        check(near_vec(curve_end(outside_arc[0]), {-10.0, 0.0}), "arc outside end");
    }

    std::vector<Curve> inside_arc = trim_curve_against_circle(arc, other_center, other_r, false);

    check(inside_arc.size() == 1, "arc trim inside count");

    if (inside_arc.size() == 1) {
        Vec2 expected_end{5.0, std::sqrt(75.0)};

        check(near_vec(curve_start(inside_arc[0]), {10.0, 0.0}), "arc inside start");
        check(near_vec(curve_end(inside_arc[0]), expected_end), "arc inside end");
    }

    if (failures == 0) {
        printf("ALL TESTS PASS\n");
    } else {
        printf("FAILURES: %d\n", failures);
    }

    return failures;
}
