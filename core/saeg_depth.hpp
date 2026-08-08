#pragma once
#include <array>

#include "saeg_scene.hpp"

namespace saeg {

inline bool add_two_depth_capsules(
    Scene& s,
    const Capsule& shallow,
    const Capsule& deep,
    double z_shallow,
    double z_deep
) {
    if (z_deep >= z_shallow) {
        return false;
    }

    if (z_shallow >= s.top_z && z_deep >= s.top_z) {
        return false;
    }

    int shallow_id = s.next_patch_id++;
    int deep_id = s.next_patch_id++;

    s.patches.push_back({shallow_id, z_shallow});
    s.patches.push_back({deep_id, z_deep});

    std::vector<Curve> shallow_boundary = make_capsule_curves(shallow);
    std::vector<Curve> deep_boundary = make_capsule_curves(deep);

    std::vector<Curve> shallow_top =
        trim_curves_against_capsule(shallow_boundary, deep, true);

    std::vector<Curve> deep_top =
        trim_curves_against_capsule(deep_boundary, shallow, true);

    std::vector<Curve> deep_inside_shallow =
        trim_curves_against_capsule(deep_boundary, shallow, false);

    for (const auto& curve : shallow_top) {
        s.edges.push_back({curve, shallow_id, 0});
    }

    for (const auto& curve : deep_top) {
        s.edges.push_back({curve, deep_id, 0});
    }

    for (const auto& curve : deep_inside_shallow) {
        s.edges.push_back({curve, deep_id, shallow_id});
    }

    s.cuts.push_back({shallow, z_shallow});
    s.cuts.push_back({deep, z_deep});

    return true;
}

} // namespace saeg
