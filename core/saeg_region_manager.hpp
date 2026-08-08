#pragma once
#include <array>

#include "saeg_path.hpp"

namespace saeg {

inline int find_region_by_z(const Scene& s, double z) {
    for (std::size_t i = 0; i < s.regions.size(); ++i) {
        if (near_eq(s.regions[i].z, z)) {
            return static_cast<int>(i);
        }
    }

    return -1;
}

inline void remove_inner_edges(Scene& s, int patch_id) {
    std::vector<TopoEdge> kept;

    for (const auto& e : s.edges) {
        if (e.inner_patch != patch_id) {
            kept.push_back(e);
        }
    }

    s.edges = kept;
}

inline bool apply_managed_path_operation(
    Scene& s,
    const std::vector<Vec2>& path,
    double radius,
    double z
) {
    if (path.size() < 2) {
        return false;
    }

    if (z >= s.top_z) {
        return false;
    }

    std::vector<Capsule> new_capsules =
        polyline_to_capsules_extended(path, radius, radius * 0.2);

    if (new_capsules.empty()) {
        return false;
    }

    int region_index = find_region_by_z(s, z);

    if (region_index >= 0) {
        Region& region = s.regions[region_index];

        for (const auto& cap : new_capsules) {
            region.capsules.push_back(cap);
        }

        std::vector<std::vector<Curve>> loops =
            build_capsule_union_region(region.capsules);

        if (loops.empty()) {
            return false;
        }

        remove_inner_edges(s, region.patch_id);

        for (const auto& loop : loops) {
            for (const auto& curve : loop) {
                s.edges.push_back({curve, region.patch_id, 0});
            }
        }

        for (const auto& cap : new_capsules) {
            s.cuts.push_back({cap, z});
        }

        return true;
    }

    int patch_id = s.next_patch_id++;

    s.patches.push_back({patch_id, z});

    Region region;

    region.patch_id = patch_id;
    region.z = z;
    region.capsules = new_capsules;

    std::vector<std::vector<Curve>> loops =
        build_capsule_union_region(region.capsules);

    if (loops.empty()) {
        return false;
    }

    for (const auto& loop : loops) {
        for (const auto& curve : loop) {
            s.edges.push_back({curve, patch_id, 0});
        }
    }

    s.regions.push_back(region);

    for (const auto& cap : new_capsules) {
        s.cuts.push_back({cap, z});
    }

    return true;
}

} // namespace saeg
