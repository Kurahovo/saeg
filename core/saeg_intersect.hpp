#pragma once
#include <array>

#include <vector>
#include <algorithm>

#include "saeg_curve.hpp"

namespace saeg {

inline bool segment_intersection(Vec2 a, Vec2 b, Vec2 c, Vec2 d, Vec2& out) {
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

inline bool segment_circle_intersections(Vec2 a, Vec2 b, Vec2 c, double r, std::vector<Vec2>& out) {
    Vec2 ab = sub(b, a);

    double len2 = dot(ab, ab);

    if (len2 < 1e-12) {
        if (near_eq(dist(a, c), r, 1e-6)) {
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

inline bool circle_intersections(Vec2 c0, double r0, Vec2 c1, double r1, Vec2& p0, Vec2& p1) {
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

inline bool intersect_curve_curve(const Curve& a, const Curve& b, std::vector<double>& params_a) {
    params_a.clear();

    std::vector<Vec2> points;

    if (a.type == CurveType::Line && b.type == CurveType::Line) {
        Vec2 p;

        if (!segment_intersection(a.p1, a.p2, b.p1, b.p2, p)) {
            return false;
        }

        points.push_back(p);
    } else if (a.type == CurveType::Line && b.type == CurveType::Arc) {
        if (!segment_circle_intersections(a.p1, a.p2, b.center, b.radius, points)) {
            return false;
        }
    } else if (a.type == CurveType::Arc && b.type == CurveType::Line) {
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

        if (curve_param_at(a, p, ua) && curve_param_at(b, p, ub)) {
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

} // namespace saeg
