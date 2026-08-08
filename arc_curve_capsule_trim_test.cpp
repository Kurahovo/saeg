#include <cstdio>
#include <cmath>
#include <vector>
#include <algorithm>

#define main capsule_union_base_main
#include "capsule_union_test.cpp"
#undef main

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

std::vector<double> intersect_arc_curve_capsule_boundary(const Curve& arc, Vec2 a, Vec2 b, double r) {
    std::vector<double> params;

    if (arc.type != CURVE_ARC) {
        return params;
    }

    auto add_point_param = [&](Vec2 p) {
        double u = 0.0;

        if (curve_param_at(arc, p, u)) {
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

    Vec2 s1a{a.x + n.x * r, a.y + n.y * r};
    Vec2 s1b{b.x + n.x * r, b.y + n.y * r};

    Vec2 s2a{a.x - n.x * r, a.y - n.y * r};
    Vec2 s2b{b.x - n.x * r, b.y - n.y * r};

    std::vector<Vec2> pts;

    if (segment_circle_intersections(s1a, s1b, arc.center, arc.radius, pts)) {
        for (const auto& p : pts) {
            add_point_param(p);
        }
    }

    pts.clear();

    if (segment_circle_intersections(s2a, s2b, arc.center, arc.radius, pts)) {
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

std::vector<Curve> trim_arc_curve_against_capsule(const Curve& arc, Vec2 a, Vec2 b, double r, bool keep_outside) {
    std::vector<double> params = intersect_arc_curve_capsule_boundary(arc, a, b, r);

    std::vector<Curve> parts = split_curve(arc, params);

    std::vector<Curve> out;

    for (const auto& part : parts) {
        Vec2 mid = point_at_curve_param(part, 0.5);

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

int real_main() {
    failures = 0;

    Vec2 capsule_a{0.0, 0.0};
    Vec2 capsule_b{10.0, 0.0};

    double capsule_r = 2.0;

    Curve arc = make_arc_angles({5.0, 0.0}, 5.0, 0.0, PI);

    std::vector<Curve> outside = trim_arc_curve_against_capsule(arc, capsule_a, capsule_b, capsule_r, true);

    check(outside.size() == 1, "arc outside count");

    if (!outside.empty()) {
        Vec2 mid = point_at_curve_param(outside[0], 0.5);

        check(near_vec(mid, {5.0, 5.0}), "arc outside midpoint");

        double e = std::sqrt(21.0);

        Vec2 expected_start{5.0 + e, 2.0};
        Vec2 expected_end{5.0 - e, 2.0};

        Vec2 start = point_at_curve_param(outside[0], 0.0);
        Vec2 end = point_at_curve_param(outside[0], 1.0);

        check(near_vec(start, expected_start), "arc outside start");
        check(near_vec(end, expected_end), "arc outside end");
    }

    std::vector<Curve> inside = trim_arc_curve_against_capsule(arc, capsule_a, capsule_b, capsule_r, false);

    check(inside.size() == 2, "arc inside count");

    if (inside.size() == 2) {
        Vec2 mid0 = point_at_curve_param(inside[0], 0.5);
        Vec2 mid1 = point_at_curve_param(inside[1], 0.5);

        check(inside_capsule(mid0, capsule_a, capsule_b, capsule_r), "arc inside first midpoint");
        check(inside_capsule(mid1, capsule_a, capsule_b, capsule_r), "arc inside second midpoint");
    }

    if (failures == 0) {
        printf("ALL TESTS PASS\n");
    } else {
        printf("FAILURES: %d\n", failures);
    }

    return failures;
}

int main() {
    return real_main();
}
