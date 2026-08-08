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

double curve_sweep(const Curve& c) {
    if (c.type == CURVE_LINE) {
        return dist(c.p1, c.p2);
    }

    return sweep_ccw(c.a0, c.a1);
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

bool curve_param_at(const Curve& c, Vec2 p, double& u_out) {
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
    Curve line = make_line({0.0, 0.0}, {10.0, 0.0});

    double u = 0.0;

    bool line_param_ok = curve_param_at(line, {3.0, 0.0}, u);

    check(line_param_ok, "line param exists");
    check(near_eq(u, 0.3), "line param value");

    std::vector<Curve> line_parts = split_curve(line, {0.3, 0.7});

    check(line_parts.size() == 3, "line split count");

    bool line_closed = true;

    for (std::size_t i = 0; i + 1 < line_parts.size(); ++i) {
        if (!near_vec(curve_end(line_parts[i]), curve_start(line_parts[i + 1]))) {
            line_closed = false;
        }
    }

    check(line_closed, "line split closed");

    double line_len = 0.0;

    for (const auto& part : line_parts) {
        line_len += curve_sweep(part);
    }

    check(near_eq(line_len, 10.0), "line split length");

    Curve arc = make_arc_angles({0.0, 0.0}, 1.0, 0.0, PI);

    bool arc_param_ok = curve_param_at(arc, {0.0, 1.0}, u);

    check(arc_param_ok, "arc param exists");
    check(near_eq(u, 0.5), "arc param value");

    std::vector<Curve> arc_parts = split_curve(arc, {0.5});

    check(arc_parts.size() == 2, "arc split count");

    bool arc_closed = true;

    for (std::size_t i = 0; i + 1 < arc_parts.size(); ++i) {
        if (!near_vec(curve_end(arc_parts[i]), curve_start(arc_parts[i + 1]))) {
            arc_closed = false;
        }
    }

    check(arc_closed, "arc split closed");

    double arc_sweep_sum = 0.0;

    for (const auto& part : arc_parts) {
        arc_sweep_sum += curve_sweep(part);
    }

    check(near_eq(arc_sweep_sum, PI), "arc split sweep");

    Curve wrapped = make_arc_angles({0.0, 0.0}, 1.0, 3.0 * PI / 2.0, PI / 2.0);

    std::vector<Curve> wrapped_parts = split_curve(wrapped, {0.5});

    check(wrapped_parts.size() == 2, "wrapped split count");

    bool wrapped_closed = true;

    for (std::size_t i = 0; i + 1 < wrapped_parts.size(); ++i) {
        if (!near_vec(curve_end(wrapped_parts[i]), curve_start(wrapped_parts[i + 1]))) {
            wrapped_closed = false;
        }
    }

    check(wrapped_closed, "wrapped split closed");
    check(near_vec(curve_end(wrapped_parts[0]), {1.0, 0.0}), "wrapped split midpoint");

    if (failures == 0) {
        printf("ALL TESTS PASS\n");
    } else {
        printf("FAILURES: %d\n", failures);
    }

    return failures;
}
