#include <cstdio>
#include <cmath>
#include <vector>
#include <algorithm>

#define main capsule_union_base_main
#include "capsule_union_test.cpp"
#undef main

struct CapsuleCut {
    Vec2 a;
    Vec2 b;
    double r;
    double z;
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

struct Scene {
    double stock_x0;
    double stock_y0;
    double stock_x1;
    double stock_y1;

    double top_z;

    std::vector<SurfacePatch> patches;
    std::vector<TopoEdge> edges;
    std::vector<CapsuleCut> cuts;
};

bool inside_stock(const Scene& s, Vec2 p) {
    return p.x >= s.stock_x0 - 1e-9 &&
           p.x <= s.stock_x1 + 1e-9 &&
           p.y >= s.stock_y0 - 1e-9 &&
           p.y <= s.stock_y1 + 1e-9;
}

double height_at_scene(const Scene& s, Vec2 p) {
    if (!inside_stock(s, p)) {
        return 9999.0;
    }

    double h = s.top_z;

    for (const auto& cut : s.cuts) {
        if (inside_capsule(p, cut.a, cut.b, cut.r)) {
            if (cut.z < h) {
                h = cut.z;
            }
        }
    }

    return h;
}

double patch_z_by_id(const Scene& s, int id) {
    for (const auto& p : s.patches) {
        if (p.id == id) {
            return p.z;
        }
    }

    return 9999.0;
}

int count_wall_height(const Scene& s, double expected) {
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

int real_main() {
    failures = 0;

    Scene s;

    s.stock_x0 = -100.0;
    s.stock_y0 = -100.0;
    s.stock_x1 = 100.0;
    s.stock_y1 = 100.0;

    s.top_z = 0.0;

    s.patches.push_back({0, s.top_z});
    s.patches.push_back({1, -20.0});

    Vec2 a1{-50.0, 0.0};
    Vec2 b1{50.0, 0.0};

    Vec2 a2{0.0, -50.0};
    Vec2 b2{0.0, 50.0};

    double r = 5.0;

    s.cuts.push_back({a1, b1, r, -20.0});
    s.cuts.push_back({a2, b2, r, -20.0});

    std::vector<Curve> boundary1 = make_capsule_curves(a1, b1, r);
    std::vector<Curve> boundary2 = make_capsule_curves(a2, b2, r);

    std::vector<Curve> pieces;

    for (const auto& c : boundary1) {
        std::vector<Curve> trimmed = trim_curve_against_capsule_simple(c, a2, b2, r, true);

        for (const auto& t : trimmed) {
            pieces.push_back(t);
        }
    }

    for (const auto& c : boundary2) {
        std::vector<Curve> trimmed = trim_curve_against_capsule_simple(c, a1, b1, r, true);

        for (const auto& t : trimmed) {
            pieces.push_back(t);
        }
    }

    check(pieces.size() == 12, "scene pieces count");

    std::vector<std::vector<Curve>> loops = assemble_loops(pieces);

    check(loops.size() == 1, "scene loop count");

    if (!loops.empty()) {
        check(loops[0].size() == 12, "scene loop size");
        check(is_loop_closed(loops[0]), "scene loop closed");

        for (const auto& curve : loops[0]) {
            s.edges.push_back({curve, 1, 0});
        }
    }

    check(s.edges.size() == 12, "scene edges count");

    check(near_eq(height_at_scene(s, {0.0, 0.0}), -20.0), "height overlap");
    check(near_eq(height_at_scene(s, {30.0, 0.0}), -20.0), "height horizontal arm");
    check(near_eq(height_at_scene(s, {0.0, 30.0}), -20.0), "height vertical arm");
    check(near_eq(height_at_scene(s, {80.0, 80.0}), 0.0), "height outside");

    check(count_wall_height(s, 20.0) == 12, "wall height count");

    if (failures == 0) {
        printf("ALL TESTS PASS\n");
    } else {
        printf("FAILURES: %d\n", failures);
    }

    return failures;
}

int main() {
    return real_main();
}
