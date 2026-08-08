#pragma once
#include <array>

#include "saeg_scene.hpp"
#include "saeg_region.hpp"

namespace saeg {

inline std::vector<Vec2> simplify_polyline(
    const std::vector<Vec2>& pts,
    double tol = 1e-6
) {
    if (pts.size() < 3) {
        return pts;
    }

    std::vector<Vec2> out;

    out.push_back(pts[0]);

    for (std::size_t i = 1; i + 1 < pts.size(); ++i) {
        Vec2 a = out.back();
        Vec2 b = pts[i];
        Vec2 c = pts[i + 1];

        double d = dist_point_segment(b, a, c);

        if (d > tol) {
            out.push_back(pts[i]);
        }
    }

    out.push_back(pts.back());

    return out;
}

inline std::vector<Capsule> polyline_to_capsules(
    const std::vector<Vec2>& points,
    double radius
) {
    std::vector<Vec2> pts = simplify_polyline(points);

    std::vector<Capsule> capsules;

    if (pts.size() < 2) {
        return capsules;
    }

    for (std::size_t i = 0; i + 1 < pts.size(); ++i) {
        Capsule cap;

        cap.a = pts[i];
        cap.b = pts[i + 1];
        cap.r = radius;

        capsules.push_back(cap);
    }

    return capsules;
}

inline std::vector<Capsule> polyline_to_capsules_extended(
    const std::vector<Vec2>& points,
    double radius,
    double extension
) {
    std::vector<Vec2> pts = simplify_polyline(points);

    std::vector<Capsule> capsules;

    if (pts.size() < 2) {
        return capsules;
    }

    for (std::size_t i = 0; i + 1 < pts.size(); ++i) {
        Vec2 a = pts[i];
        Vec2 b = pts[i + 1];

        double len = dist(a, b);

        if (len < 1e-9) {
            continue;
        }

        Vec2 dir;
        dir.x = (b.x - a.x) / len;
        dir.y = (b.y - a.y) / len;

        if (i > 0) {
            a.x -= dir.x * extension;
            a.y -= dir.y * extension;
        }

        if (i + 1 < pts.size() - 1) {
            b.x += dir.x * extension;
            b.y += dir.y * extension;
        }

        Capsule cap;

        cap.a = a;
        cap.b = b;
        cap.r = radius;

        capsules.push_back(cap);
    }

    return capsules;
}

inline bool add_capsule_region_patch(
    Scene& s,
    const std::vector<Capsule>& capsules,
    double z
) {
    if (z >= s.top_z) {
        return false;
    }

    std::vector<std::vector<Curve>> loops = build_capsule_union_region(capsules);

    if (loops.empty()) {
        return false;
    }

    int patch_id = s.next_patch_id++;

    s.patches.push_back({patch_id, z});

    for (const auto& loop : loops) {
        for (const auto& curve : loop) {
            s.edges.push_back({curve, patch_id, 0});
        }
    }

    for (const auto& cap : capsules) {
        s.cuts.push_back({cap, z});
    }

    return true;
}

} // namespace saeg
