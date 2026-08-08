#pragma once
#include <array>

#include "saeg_scene.hpp"

namespace saeg {

inline int find_exact_circle_cut(const Scene& s, const Circle& circle) {
    for (std::size_t i = 0; i < s.circle_cuts.size(); ++i) {
        const CircleCut& cut = s.circle_cuts[i];

        if (near_vec(cut.circle.center, circle.center) &&
            near_eq(cut.circle.r, circle.r)) {
            return static_cast<int>(i);
        }
    }

    return -1;
}

inline int find_parent_circle_cut(const Scene& s, const Circle& circle) {
    int best = -1;
    double best_radius = 1e300;

    for (std::size_t i = 0; i < s.circle_cuts.size(); ++i) {
        const CircleCut& cut = s.circle_cuts[i];

        double d = dist(circle.center, cut.circle.center);

        if (d + circle.r <= cut.circle.r + 1e-7) {
            if (cut.circle.r < best_radius) {
                best_radius = cut.circle.r;
                best = static_cast<int>(i);
            }
        }
    }

    return best;
}

inline bool add_circle_hole(Scene& s, const Circle& circle, double z) {
    int exact = find_exact_circle_cut(s, circle);

    if (exact >= 0) {
        if (z < s.circle_cuts[exact].z) {
            s.circle_cuts[exact].z = z;
            update_patch_z(s, s.circle_cuts[exact].patch_id, z);
            return true;
        }

        return false;
    }

    int parent = find_parent_circle_cut(s, circle);

    int outer_patch = 0;
    double outer_z = s.top_z;

    if (parent >= 0) {
        outer_patch = s.circle_cuts[parent].patch_id;
        outer_z = s.circle_cuts[parent].z;

        if (z >= outer_z) {
            return false;
        }
    } else {
        if (z >= s.top_z) {
            return false;
        }
    }

    int patch_id = s.next_patch_id++;

    s.patches.push_back({patch_id, z});

    std::vector<Curve> boundary = make_circle_curves(circle);

    for (const auto& curve : boundary) {
        s.edges.push_back({curve, patch_id, outer_patch});
    }

    s.circle_cuts.push_back({circle, z, patch_id});

    return true;
}

} // namespace saeg
