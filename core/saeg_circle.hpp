#pragma once
#include <array>

#include "saeg_intersect.hpp"

namespace saeg {

struct Circle {
    Vec2 center;
    double r;
};

inline bool inside_circle(Vec2 p, const Circle& circle) {
    return dist(p, circle.center) <= circle.r + 1e-7;
}

inline std::vector<Curve> make_circle_curves(const Circle& circle) {
    std::vector<Curve> curves;

    curves.push_back(make_arc_angles(circle.center, circle.r, 0.0, PI));
    curves.push_back(make_arc_angles(circle.center, circle.r, PI, 0.0));

    return curves;
}

inline std::vector<double> intersect_curve_circle_boundary(
    const Curve& c,
    const Circle& circle
) {
    std::vector<double> params;

    std::vector<Curve> boundary = make_circle_curves(circle);

    for (const auto& b : boundary) {
        std::vector<double> tmp;

        if (intersect_curve_curve(c, b, tmp)) {
            for (double p : tmp) {
                params.push_back(p);
            }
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

inline std::vector<Curve> trim_curve_against_circle(
    const Curve& c,
    const Circle& circle,
    bool keep_outside
) {
    std::vector<double> params = intersect_curve_circle_boundary(c, circle);

    std::vector<Curve> parts = split_curve(c, params);

    std::vector<Curve> out;

    for (const auto& part : parts) {
        Vec2 mid = point_at_curve_param(part, 0.5);

        bool inside = inside_circle(mid, circle);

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

inline std::vector<Curve> trim_curves_against_circle(
    const std::vector<Curve>& curves,
    const Circle& circle,
    bool keep_outside
) {
    std::vector<Curve> out;

    for (const auto& c : curves) {
        std::vector<Curve> parts = trim_curve_against_circle(c, circle, keep_outside);

        for (const auto& p : parts) {
            out.push_back(p);
        }
    }

    return out;
}

} // namespace saeg
