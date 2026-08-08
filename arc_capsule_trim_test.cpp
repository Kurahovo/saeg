#include <cstdio>
#include <cmath>
#include <vector>
#include <algorithm>

struct Vec2 {
    double x;
    double y;
};

struct Segment {
    Vec2 a;
    Vec2 b;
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

Arc make_arc_angles(Vec2 center, double radius, double a0, double a1) {
    Arc arc;

    arc.center = center;
    arc.radius = radius;

    arc.a0 = norm_angle(a0);
    arc.a1 = norm_angle(a1);

    return arc;
}

Vec2 point_at_arc_param(const Arc& arc, double u) {
    if (u < 0.0) u = 0.0;
    if (u > 1.0) u = 1.0;

    double sw = sweep_ccw(arc.a0, arc.a1);

    double angle = norm_angle(arc.a0 + sw * u);

    return point_at_angle(arc.center, arc.radius, angle);
}

bool arc_param_at(const Arc& arc, Vec2 p, double& u_out) {
    double d = dist(p, arc.center);

    if (!near_eq(d, arc.radius)) {
        return false;
    }

    double angle = std::atan2(p.y - arc.center.y, p.x - arc.center.x);

    double sw = sweep_ccw(arc.a0, arc.a1);

    double diff = norm_angle(angle - arc.a0);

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

std::vector<Arc> split_arc(const Arc& arc, std::vector<double> params) {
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

    std::vector<Arc> out;

    for (std::size_t i = 0; i + 1 < clean.size(); ++i) {
        double u0 = clean[i];
        double u1 = clean[i + 1];

        if (u1 - u0 < 1e-7) {
            continue;
        }

        double sw = sweep_ccw(arc.a0, arc.a1);

        double ang0 = norm_angle(arc.a0 + sw * u0);
        double ang1 = norm_angle(arc.a0 + sw * u1);

        out.push_back(make_arc_angles(arc.center, arc.radius, ang0, ang1));
    }

    return out;
}

Vec2 point_at_segment(const Segment& s, double t) {
    if (t < 0.0) t = 0.0;
    if (t > 1.0) t = 1.0;

    return {s.a.x + (s.b.x - s.a.x) * t,
            s.a.y + (s.b.y - s.a.y) * t};
}

double dist_point_segment(Vec2 p, Vec2 a, Vec2 b) {
    Vec2 ab = sub(b, a);
    Vec2 ap = sub(p, a);

    double len2 = dot(ab, ab);

    double t = 0.0;

    if (len2 > 1e-12) {
        t = dot(ap, ab) / len2;
    }

    if (t < 0.0) t = 0.0;
    if (t > 1.0) t = 1.0;

    Vec2 c = point_at_segment({a, b}, t);

    return dist(p, c);
}

bool inside_capsule(Vec2 p, Vec2 a, Vec2 b, double r) {
    return dist_point_segment(p, a, b) <= r + 1e-7;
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

    Vec2 closest = point_at_segment({a, b}, t);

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

        out.push_back(point_at_segment({a, b}, tt));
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

std::vector<double> intersect_arc_capsule_boundary(const Arc& arc, Vec2 a, Vec2 b, double r) {
    std::vector<double> params;

    auto add_point_param = [&](Vec2 p) {
        double u = 0.0;

        if (arc_param_at(arc, p, u)) {
            if (u > 1e-7 && u < 1.0 - 1e-7) {
                params.push_back(u);
            }
        }
    };

    double len = dist(a, b);

    if (len < 1e-12) {
        Vec2 p0;
        Vec2 p1;

        if (circle_intersections(arc.center, arc.radius, a, r, p0, p1)) {
            add_point_param(p0);
            add_point_param(p1);
        }

        return params;
    }

    Vec2 d;
    d.x = (b.x - a.x) / len;
    d.y = (b.y - a.y) / len;

    Vec2 n;
    n.x = -d.y;
    n.y = d.x;

    Segment side1{{a.x + n.x * r, a.y + n.y * r},
                  {b.x + n.x * r, b.y + n.y * r}};

    Segment side2{{a.x - n.x * r, a.y - n.y * r},
                  {b.x - n.x * r, b.y - n.y * r}};

    std::vector<Vec2> pts;

    if (segment_circle_intersections(side1.a, side1.b, arc.center, arc.radius, pts)) {
        for (const auto& p : pts) {
            add_point_param(p);
        }
    }

    pts.clear();

    if (segment_circle_intersections(side2.a, side2.b, arc.center, arc.radius, pts)) {
        for (const auto& p : pts) {
            add_point_param(p);
        }
    }

    Vec2 p0;
    Vec2 p1;

    if (circle_intersections(arc.center, arc.radius, a, r, p0, p1)) {
        if (dot(sub(p0, a), d) <= 1e-7) {
            add_point_param(p0);
        }

        if (dot(sub(p1, a), d) <= 1e-7) {
            add_point_param(p1);
        }
    }

    if (circle_intersections(arc.center, arc.radius, b, r, p0, p1)) {
        if (dot(sub(p0, b), d) >= -1e-7) {
            add_point_param(p0);
        }

        if (dot(sub(p1, b), d) >= -1e-7) {
            add_point_param(p1);
        }
    }

    std::sort(params.begin(), params.end());

    std::vector<double> clean;

    for (double p : params) {
        if (clean.empty() || std::fabs(p - clean.back()) > 1e-7) {
            clean.push_back(p);
        }
    }

    return clean;
}

std::vector<Arc> trim_arc_against_capsule(const Arc& arc, Vec2 a, Vec2 b, double r, bool keep_outside) {
    std::vector<double> params = intersect_arc_capsule_boundary(arc, a, b, r);

    std::vector<Arc> parts = split_arc(arc, params);

    std::vector<Arc> out;

    for (const auto& part : parts) {
        Vec2 mid = point_at_arc_param(part, 0.5);

        bool inside = inside_capsule(mid, a, b, r);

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
    Vec2 capsule_a{0.0, 0.0};
    Vec2 capsule_b{10.0, 0.0};

    double capsule_r = 2.0;

    Arc arc = make_arc_angles({5.0, 0.0}, 5.0, 0.0, PI);

    std::vector<Arc> outside = trim_arc_against_capsule(arc, capsule_a, capsule_b, capsule_r, true);

    check(outside.size() == 1, "outside count");

    if (!outside.empty()) {
        Vec2 mid = point_at_arc_param(outside[0], 0.5);

        check(near_vec(mid, {5.0, 5.0}), "outside midpoint");

        double e = std::sqrt(21.0);

        Vec2 expected_start{5.0 + e, 2.0};
        Vec2 expected_end{5.0 - e, 2.0};

        Vec2 start = point_at_arc_param(outside[0], 0.0);
        Vec2 end = point_at_arc_param(outside[0], 1.0);

        check(near_vec(start, expected_start), "outside start");
        check(near_vec(end, expected_end), "outside end");
    }

    std::vector<Arc> inside = trim_arc_against_capsule(arc, capsule_a, capsule_b, capsule_r, false);

    check(inside.size() == 2, "inside count");

    if (inside.size() == 2) {
        Vec2 mid0 = point_at_arc_param(inside[0], 0.5);
        Vec2 mid1 = point_at_arc_param(inside[1], 0.5);

        check(inside_capsule(mid0, capsule_a, capsule_b, capsule_r), "inside first midpoint");
        check(inside_capsule(mid1, capsule_a, capsule_b, capsule_r), "inside second midpoint");
    }

    if (failures == 0) {
        printf("ALL TESTS PASS\n");
    } else {
        printf("FAILURES: %d\n", failures);
    }

    return failures;
}
