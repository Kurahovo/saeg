#pragma once
#include <array>

#include "saeg_boolean.hpp"
#include "saeg_circle.hpp"

namespace saeg {

struct CapsuleCut {
    Capsule cap;
    double z;
};

struct CircleCut {
    Circle circle;
    double z;
    int patch_id;
};

struct SurfacePatch {
    int id;
    double z;
};

struct TopoEdge {
    Curve curve;
    int inner_patch;
    int outer_patch;
};

struct Region {
    int patch_id;
    double z;
    std::vector<Capsule> capsules;
};

struct Scene {
    double stock_x0;
    double stock_y0;
    double stock_x1;
    double stock_y1;

    double top_z;

    int next_patch_id;

    std::vector<SurfacePatch> patches;
    std::vector<TopoEdge> edges;

    std::vector<CapsuleCut> cuts;
    std::vector<CircleCut> circle_cuts;

    std::vector<Region> regions;
};

inline Scene create_stock_scene(double x0, double y0, double x1, double y1) {
    Scene s;

    s.stock_x0 = x0;
    s.stock_y0 = y0;
    s.stock_x1 = x1;
    s.stock_y1 = y1;

    s.top_z = 0.0;

    s.next_patch_id = 1;

    s.patches.push_back({0, s.top_z});

    return s;
}

inline bool inside_stock(const Scene& s, Vec2 p) {
    return p.x >= s.stock_x0 - 1e-9 &&
           p.x <= s.stock_x1 + 1e-9 &&
           p.y >= s.stock_y0 - 1e-9 &&
           p.y <= s.stock_y1 + 1e-9;
}

inline double height_at_scene(const Scene& s, Vec2 p) {
    if (!inside_stock(s, p)) {
        return 9999.0;
    }

    double h = s.top_z;

    for (const auto& cut : s.cuts) {
        if (inside_capsule(p, cut.cap)) {
            if (cut.z < h) {
                h = cut.z;
            }
        }
    }

    for (const auto& cut : s.circle_cuts) {
        if (inside_circle(p, cut.circle)) {
            if (cut.z < h) {
                h = cut.z;
            }
        }
    }

    return h;
}

inline double patch_z_by_id(const Scene& s, int id) {
    for (const auto& p : s.patches) {
        if (p.id == id) {
            return p.z;
        }
    }

    return 9999.0;
}

inline void update_patch_z(Scene& s, int id, double z) {
    for (auto& p : s.patches) {
        if (p.id == id) {
            p.z = z;
            return;
        }
    }
}

inline int count_wall_height(const Scene& s, double expected) {
    int count = 0;

    for (const auto& e : s.edges) {
        double inner_z = patch_z_by_id(s, e.inner_patch);
        double outer_z = patch_z_by_id(s, e.outer_patch);

        if (near_eq(outer_z - inner_z, expected)) {
            ++count;
        }
    }

    return count;
}

inline bool add_capsule_union_patch(
    Scene& s,
    const Capsule& a,
    const Capsule& b,
    double z
) {
    if (z >= s.top_z) {
        return false;
    }

    std::vector<std::vector<Curve>> loops = union_capsules_boundary(a, b);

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

    s.cuts.push_back({a, z});
    s.cuts.push_back({b, z});

    return true;
}

} // namespace saeg
