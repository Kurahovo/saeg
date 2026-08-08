#pragma once
#include <array>

#include "saeg_scene.hpp"

namespace saeg {

inline std::vector<std::vector<Curve>> union_circle_capsule_boundary(
    const Circle& circle,
    const Capsule& capsule
) {
    std::vector<Curve> pieces;

    std::vector<Curve> circle_boundary = make_circle_curves(circle);
    std::vector<Curve> capsule_boundary = make_capsule_curves(capsule);

    std::vector<Curve> circle_outside =
        trim_curves_against_capsule(circle_boundary, capsule, true);

    std::vector<Curve> capsule_outside =
        trim_curves_against_circle(capsule_boundary, circle, true);

    for (const auto& c : circle_outside) {
        pieces.push_back(c);
    }

    for (const auto& c : capsule_outside) {
        pieces.push_back(c);
    }

    return assemble_loops(pieces);
}

inline bool add_circle_capsule_patch(
    Scene& s,
    const Circle& circle,
    const Capsule& capsule,
    double z
) {
    if (z >= s.top_z) {
        return false;
    }

    std::vector<std::vector<Curve>> loops =
        union_circle_capsule_boundary(circle, capsule);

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

    s.circle_cuts.push_back({circle, z, patch_id});
    s.cuts.push_back({capsule, z});

    return true;
}

} // namespace saeg
