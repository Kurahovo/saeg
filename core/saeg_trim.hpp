#pragma once
#include <array>

#include "saeg_capsule.hpp"

namespace saeg {

inline std::vector<Curve> trim_curve_against_capsule(
    const Curve& c,
    const Capsule& cap,
    bool keep_outside
) {
    std::vector<double> params = intersect_curve_capsule_boundary(c, cap);

    std::vector<Curve> parts = split_curve(c, params);

    std::vector<Curve> out;

    for (const auto& part : parts) {
        Vec2 mid = point_at_curve_param(part, 0.5);

        bool inside = inside_capsule(mid, cap);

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

inline std::vector<Curve> trim_curves_against_capsule(
    const std::vector<Curve>& curves,
    const Capsule& cap,
    bool keep_outside
) {
    std::vector<Curve> out;

    for (const auto& c : curves) {
        std::vector<Curve> parts = trim_curve_against_capsule(c, cap, keep_outside);

        for (const auto& p : parts) {
            out.push_back(p);
        }
    }

    return out;
}

} // namespace saeg
