#pragma once
#include <array>

#include <vector>
#include <algorithm>

#include "saeg_math.hpp"

namespace saeg {

enum class CurveType {
    Line,
    Arc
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

inline Curve make_line(Vec2 p1, Vec2 p2) {
    Curve c;

    c.type = CurveType::Line;

    c.p1 = p1;
    c.p2 = p2;

    c.center = {0.0, 0.0};
    c.radius = 0.0;

    c.a0 = 0.0;
    c.a1 = 0.0;

    return c;
}

inline Curve make_arc_angles(Vec2 center, double radius, double a0, double a1) {
    Curve c;

    c.type = CurveType::Arc;

    c.center = center;
    c.radius = radius;

    c.a0 = norm_angle(a0);
    c.a1 = norm_angle(a1);

    c.p1 = point_at_angle(center, radius, c.a0);
    c.p2 = point_at_angle(center, radius, c.a1);

    return c;
}

inline Curve make_arc_points(Vec2 center, double radius, Vec2 start, Vec2 end) {
    double a0 = std::atan2(start.y - center.y, start.x - center.x);
    double a1 = std::atan2(end.y - center.y, end.x - center.x);

    return make_arc_angles(center, radius, a0, a1);
}

inline Vec2 curve_start(const Curve& c) {
    if (c.type == CurveType::Line) {
        return c.p1;
    }

    return point_at_angle(c.center, c.radius, c.a0);
}

inline Vec2 curve_end(const Curve& c) {
    if (c.type == CurveType::Line) {
        return c.p2;
    }

    return point_at_angle(c.center, c.radius, c.a1);
}

inline Vec2 point_at_curve_param(const Curve& c, double u) {
    if (u < 0.0) u = 0.0;
    if (u > 1.0) u = 1.0;

    if (c.type == CurveType::Line) {
        return {c.p1.x + (c.p2.x - c.p1.x) * u,
                c.p1.y + (c.p2.y - c.p1.y) * u};
    }

    double sw = sweep_ccw(c.a0, c.a1);

    double angle = norm_angle(c.a0 + sw * u);

    return point_at_angle(c.center, c.radius, angle);
}

inline double curve_measure(const Curve& c) {
    if (c.type == CurveType::Line) {
        return dist(c.p1, c.p2);
    }

    return sweep_ccw(c.a0, c.a1);
}

inline bool curve_param_at(const Curve& c, Vec2 p, double& u_out) {
    if (c.type == CurveType::Line) {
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

        if (dist(projected, p) > 1e-6) {
            return false;
        }

        u_out = t;

        return true;
    }

    double d = dist(p, c.center);

    if (!near_eq(d, c.radius, 1e-6)) {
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

inline std::vector<Curve> split_curve(const Curve& c, std::vector<double> params) {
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

        if (c.type == CurveType::Line) {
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

inline bool curves_closed(const std::vector<Curve>& curves) {
    if (curves.empty()) {
        return false;
    }

    for (std::size_t i = 0; i < curves.size(); ++i) {
        std::size_t j = (i + 1) % curves.size();

        if (!near_vec(curve_end(curves[i]), curve_start(curves[j]))) {
            return false;
        }
    }

    return true;
}

} // namespace saeg
