#pragma once
#include <array>

#include "saeg_boolean.hpp"

namespace saeg {

struct BBox {
    double x0;
    double y0;
    double x1;
    double y1;
};

inline bool bbox_overlap(const BBox& a, const BBox& b) {
    return a.x0 <= b.x1 + 1e-9 &&
           b.x0 <= a.x1 + 1e-9 &&
           a.y0 <= b.y1 + 1e-9 &&
           b.y0 <= a.y1 + 1e-9;
}

inline BBox curve_bbox(const Curve& c) {
    if (c.type == CurveType::Line) {
        BBox b;
        b.x0 = std::min(c.p1.x, c.p2.x);
        b.y0 = std::min(c.p1.y, c.p2.y);
        b.x1 = std::max(c.p1.x, c.p2.x);
        b.y1 = std::max(c.p1.y, c.p2.y);
        return b;
    }

    BBox b;
    b.x0 = c.center.x - c.radius;
    b.y0 = c.center.y - c.radius;
    b.x1 = c.center.x + c.radius;
    b.y1 = c.center.y + c.radius;
    return b;
}

inline BBox capsule_bbox(const Capsule& cap) {
    BBox b;
    b.x0 = std::min(cap.a.x, cap.b.x) - cap.r;
    b.y0 = std::min(cap.a.y, cap.b.y) - cap.r;
    b.x1 = std::max(cap.a.x, cap.b.x) + cap.r;
    b.y1 = std::max(cap.a.y, cap.b.y) + cap.r;
    return b;
}

inline bool inside_any_capsule(Vec2 p, const std::vector<Capsule>& capsules) {
    for (const auto& cap : capsules) {
        if (inside_capsule(p, cap)) {
            return true;
        }
    }

    return false;
}

inline std::vector<double> intersect_curve_with_curves(
    const Curve& c,
    const std::vector<Curve>& curves
) {
    std::vector<double> params;

    BBox cb = curve_bbox(c);

    for (const auto& other : curves) {
        if (!bbox_overlap(cb, curve_bbox(other))) {
            continue;
        }

        std::vector<double> tmp;

        if (intersect_curve_curve(c, other, tmp)) {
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

inline std::vector<Curve> trim_curve_outside_region(
    const Curve& c,
    const std::vector<Curve>& region_curves,
    const std::vector<Capsule>& region_capsules
) {
    std::vector<double> params = intersect_curve_with_curves(c, region_curves);

    std::vector<Curve> parts = split_curve(c, params);

    std::vector<Curve> out;

    for (const auto& part : parts) {
        Vec2 mid = point_at_curve_param(part, 0.5);

        if (!inside_any_capsule(mid, region_capsules)) {
            out.push_back(part);
        }
    }

    return out;
}

inline std::vector<Curve> add_capsule_to_region_boundary(
    const std::vector<Curve>& boundary,
    const std::vector<Capsule>& processed_capsules,
    const Capsule& new_capsule
) {
    std::vector<Curve> out;

    BBox capb = capsule_bbox(new_capsule);

    for (const auto& c : boundary) {
        if (!bbox_overlap(capb, curve_bbox(c))) {
            out.push_back(c);
            continue;
        }

        std::vector<Curve> kept = trim_curve_against_capsule(c, new_capsule, true);

        for (const auto& k : kept) {
            out.push_back(k);
        }
    }

    std::vector<Curve> new_boundary = make_capsule_curves(new_capsule);

    for (const auto& c : new_boundary) {
        std::vector<Curve> outside_parts =
            trim_curve_outside_region(c, boundary, processed_capsules);

        for (const auto& p : outside_parts) {
            out.push_back(p);
        }
    }

    return out;
}

inline std::vector<std::vector<Curve>> build_capsule_union_region(
    const std::vector<Capsule>& capsules
) {
    if (capsules.empty()) {
        return {};
    }

    std::vector<Curve> boundary = make_capsule_curves(capsules[0]);

    std::vector<Capsule> processed;
    processed.push_back(capsules[0]);

    for (std::size_t i = 1; i < capsules.size(); ++i) {
        boundary = add_capsule_to_region_boundary(
            boundary,
            processed,
            capsules[i]
        );

        processed.push_back(capsules[i]);
    }

    return assemble_loops(boundary);
}

} // namespace saeg
