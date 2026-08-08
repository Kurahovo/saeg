#pragma once
#include <array>

#include "saeg_region_manager.hpp"

namespace saeg {

inline std::vector<Curve> flatten_loops(
    const std::vector<std::vector<Curve>>& loops
) {
    std::vector<Curve> out;
    for (const auto& loop : loops) {
        for (const auto& c : loop) {
            out.push_back(c);
        }
    }
    return out;
}

inline std::vector<Curve> region_current_boundary(const Region& region) {
    return flatten_loops(build_capsule_union_region(region.capsules));
}

inline std::vector<Curve> trim_curve_outside_capsules(
    const Curve& c,
    const std::vector<Capsule>& capsules
) {
    std::vector<Curve> current;
    current.push_back(c);

    for (const auto& cap : capsules) {
        std::vector<Curve> next;
        for (const auto& cur : current) {
            std::vector<Curve> kept = trim_curve_against_capsule(cur, cap, true);
            for (const auto& k : kept) {
                next.push_back(k);
            }
        }
        current = next;
    }

    return current;
}

inline void add_capsules_to_same_region(
    Scene& s,
    Region& region,
    const std::vector<Capsule>& new_caps
) {
    std::vector<Curve> boundary;

    for (const auto& e : s.edges) {
        if (e.inner_patch == region.patch_id && e.outer_patch == 0) {
            boundary.push_back(e.curve);
        }
    }

    s.edges.erase(
        std::remove_if(s.edges.begin(), s.edges.end(),
            [&](const TopoEdge& e) {
                return e.inner_patch == region.patch_id && e.outer_patch == 0;
            }),
        s.edges.end());

    for (const auto& cap : new_caps) {
        boundary = add_capsule_to_region_boundary(boundary, region.capsules, cap);

        region.capsules.push_back(cap);
        s.cuts.push_back({cap, region.z});
    }

    for (const auto& c : boundary) {
        s.edges.push_back({c, region.patch_id, 0});
    }
}

inline bool apply_capsules_operation(
    Scene& s,
    const std::vector<Capsule>& new_caps,
    double z
) {
    if (new_caps.empty()) {
        return false;
    }

    if (z >= s.top_z) {
        return false;
    }

    int same = find_region_by_z(s, z);

    if (same >= 0) {
        add_capsules_to_same_region(s, s.regions[same], new_caps);
        return true;
    }

    struct RegionInfo {
        Region* region;
        std::vector<Curve> curves;
    };

    std::vector<RegionInfo> infos;

    for (auto& region : s.regions) {
        RegionInfo info;
        info.region = &region;
        info.curves = region_current_boundary(region);
        infos.push_back(info);
    }

    int new_patch = s.next_patch_id++;
    s.patches.push_back({new_patch, z});

    for (auto& info : infos) {
        if (info.region->z > z) {
            std::vector<Curve> old_top_curves;
            std::vector<TopoEdge> kept;

            for (const auto& e : s.edges) {
                bool is_old_top =
                    e.inner_patch == info.region->patch_id &&
                    e.outer_patch == 0;

                if (is_old_top) {
                    old_top_curves.push_back(e.curve);
                } else {
                    kept.push_back(e);
                }
            }

            s.edges = kept;

            for (const auto& curve : old_top_curves) {
                std::vector<Curve> outside =
                    trim_curve_outside_capsules(curve, new_caps);

                for (const auto& o : outside) {
                    s.edges.push_back({o, info.region->patch_id, 0});
                }
            }
        }
    }

    std::vector<Curve> all_curves;
    for (const auto& info : infos) {
        for (const auto& curve : info.curves) {
            all_curves.push_back(curve);
        }
    }

    std::vector<Curve> new_boundary =
        flatten_loops(build_capsule_union_region(new_caps));

    for (const auto& curve : new_boundary) {
        std::vector<double> params =
            intersect_curve_with_curves(curve, all_curves);

        std::vector<Curve> parts = split_curve(curve, params);

        for (const auto& part : parts) {
            Vec2 mid = point_at_curve_param(part, 0.5);

            bool discard = false;
            for (const auto& info : infos) {
                if (info.region->z < z &&
                    inside_any_capsule(mid, info.region->capsules)) {
                    discard = true;
                    break;
                }
            }

            if (discard) continue;

            int outer = 0;
            for (const auto& info : infos) {
                if (info.region->z > z &&
                    inside_any_capsule(mid, info.region->capsules)) {
                    outer = info.region->patch_id;
                    break;
                }
            }

            s.edges.push_back({part, new_patch, outer});
        }
    }

    Region new_region;
    new_region.patch_id = new_patch;
    new_region.z = z;
    new_region.capsules = new_caps;
    s.regions.push_back(new_region);

    for (const auto& cap : new_caps) {
        s.cuts.push_back({cap, z});
    }

    return true;
}

inline bool apply_depth_path_operation(
    Scene& s,
    const std::vector<Vec2>& path,
    double radius,
    double z
) {
    if (path.size() < 2) {
        return false;
    }

    std::vector<Capsule> caps =
        polyline_to_capsules_extended(path, radius, radius * 0.2);

    return apply_capsules_operation(s, caps, z);
}

inline bool apply_hole_operation(
    Scene& s,
    const Circle& circle,
    double z
) {
    Capsule cap;
    cap.a = circle.center;
    cap.b = circle.center;
    cap.r = circle.r;

    std::vector<Capsule> caps;
    caps.push_back(cap);

    return apply_capsules_operation(s, caps, z);
}

} // namespace saeg
