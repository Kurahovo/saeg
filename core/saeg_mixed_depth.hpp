#pragma once
#include <array>

#include "saeg_scene.hpp"

namespace saeg {

inline bool add_deeper_circle_with_capsule(
    Scene& s,
    const Circle& circle,
    const Capsule& capsule,
    double z_circle,
    double z_capsule
) {
    if (z_circle >= z_capsule) {
        return false;
    }

    if (z_capsule >= s.top_z) {
        return false;
    }

    int capsule_patch_id = s.next_patch_id++;
    int circle_patch_id = s.next_patch_id++;

    s.patches.push_back({capsule_patch_id, z_capsule});
    s.patches.push_back({circle_patch_id, z_circle});

    std::vector<Curve> capsule_boundary = make_capsule_curves(capsule);
    std::vector<Curve> circle_boundary = make_circle_curves(circle);

    std::vector<Curve> capsule_top =
        trim_curves_against_circle(capsule_boundary, circle, true);

    std::vector<Curve> circle_top =
        trim_curves_against_capsule(circle_boundary, capsule, true);

    std::vector<Curve> circle_inside_capsule =
        trim_curves_against_capsule(circle_boundary, capsule, false);

    for (const auto& curve : capsule_top) {
        s.edges.push_back({curve, capsule_patch_id, 0});
    }

    for (const auto& curve : circle_top) {
        s.edges.push_back({curve, circle_patch_id, 0});
    }

    for (const auto& curve : circle_inside_capsule) {
        s.edges.push_back({curve, circle_patch_id, capsule_patch_id});
    }

    s.circle_cuts.push_back({circle, z_circle, circle_patch_id});
    s.cuts.push_back({capsule, z_capsule});

    return true;
}

} // namespace saeg
