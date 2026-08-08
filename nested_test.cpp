#include <cstdio>
#include <cmath>
#include <vector>

struct Vec2 {
    double x;
    double y;
};

struct BoundaryEdge {
    Vec2 p1;
    Vec2 p2;
    Vec2 center;
    double radius;
};

struct SurfacePatch {
    int id;
    double z;
};

struct TopoEdge {
    BoundaryEdge curve;
    int inner_patch;
    int outer_patch;
};

struct CircleCut {
    Vec2 center;
    double r;
    double z;
    int patch_id;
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
    std::vector<CircleCut> cuts;
};

double dist(Vec2 a, Vec2 b) {
    double dx = b.x - a.x;
    double dy = b.y - a.y;

    return std::sqrt(dx * dx + dy * dy);
}

bool near_eq(double a, double b) {
    return std::fabs(a - b) <= 1e-9;
}

bool near_vec(Vec2 a, Vec2 b) {
    return near_eq(a.x, b.x) && near_eq(a.y, b.y);
}

bool inside_circle(Vec2 p, Vec2 c, double r) {
    return dist(p, c) <= r + 1e-9;
}

BoundaryEdge make_arc(Vec2 p1, Vec2 p2, Vec2 center, double radius) {
    BoundaryEdge e;

    e.p1 = p1;
    e.p2 = p2;
    e.center = center;
    e.radius = radius;

    return e;
}

std::vector<BoundaryEdge> make_circle_boundary(Vec2 c, double r) {
    std::vector<BoundaryEdge> edges;

    Vec2 p1{c.x + r, c.y};
    Vec2 p2{c.x - r, c.y};

    edges.push_back(make_arc(p1, p2, c, r));
    edges.push_back(make_arc(p2, p1, c, r));

    return edges;
}

bool is_closed(const std::vector<BoundaryEdge>& edges) {
    if (edges.empty()) {
        return false;
    }

    for (std::size_t i = 0; i < edges.size(); ++i) {
        std::size_t j = (i + 1) % edges.size();

        if (!near_vec(edges[i].p2, edges[j].p1)) {
            return false;
        }
    }

    return true;
}

Scene create_stock_scene() {
    Scene s;

    s.stock_x0 = 0.0;
    s.stock_y0 = 0.0;
    s.stock_x1 = 500.0;
    s.stock_y1 = 500.0;

    s.top_z = 0.0;
    s.next_patch_id = 1;

    s.patches.push_back({0, s.top_z});

    return s;
}

bool inside_stock(const Scene& s, Vec2 p) {
    return p.x >= s.stock_x0 - 1e-9 &&
           p.x <= s.stock_x1 + 1e-9 &&
           p.y >= s.stock_y0 - 1e-9 &&
           p.y <= s.stock_y1 + 1e-9;
}

double patch_z_by_id(const Scene& s, int id) {
    for (const auto& p : s.patches) {
        if (p.id == id) {
            return p.z;
        }
    }

    return 9999.0;
}

void update_patch_z(Scene& s, int id, double z) {
    for (auto& p : s.patches) {
        if (p.id == id) {
            p.z = z;
            return;
        }
    }
}

int find_exact_circle(const Scene& s, Vec2 center, double r) {
    for (std::size_t i = 0; i < s.cuts.size(); ++i) {
        if (near_vec(s.cuts[i].center, center) && near_eq(s.cuts[i].r, r)) {
            return static_cast<int>(i);
        }
    }

    return -1;
}

int find_parent_circle(const Scene& s, Vec2 center, double r) {
    int best = -1;
    double best_radius = 1e300;

    for (std::size_t i = 0; i < s.cuts.size(); ++i) {
        const CircleCut& cut = s.cuts[i];

        double d = dist(center, cut.center);

        if (d + r <= cut.r + 1e-9) {
            if (cut.r < best_radius) {
                best_radius = cut.r;
                best = static_cast<int>(i);
            }
        }
    }

    return best;
}

void apply_circle_cut(Scene& s, Vec2 center, double r, double z_bottom) {
    int exact = find_exact_circle(s, center, r);

    if (exact >= 0) {
        if (z_bottom < s.cuts[exact].z) {
            s.cuts[exact].z = z_bottom;
            update_patch_z(s, s.cuts[exact].patch_id, z_bottom);
        }

        return;
    }

    int parent = find_parent_circle(s, center, r);

    int outer_patch = 0;
    double outer_z = s.top_z;

    if (parent >= 0) {
        outer_patch = s.cuts[parent].patch_id;
        outer_z = s.cuts[parent].z;

        if (z_bottom >= outer_z) {
            return;
        }
    } else {
        if (z_bottom >= s.top_z) {
            return;
        }
    }

    CircleCut cut;

    cut.center = center;
    cut.r = r;
    cut.z = z_bottom;
    cut.patch_id = s.next_patch_id++;

    s.cuts.push_back(cut);
    s.patches.push_back({cut.patch_id, z_bottom});

    std::vector<BoundaryEdge> boundary = make_circle_boundary(center, r);

    for (const auto& e : boundary) {
        s.edges.push_back({e, cut.patch_id, outer_patch});
    }
}

double height_at_scene(const Scene& s, Vec2 p) {
    if (!inside_stock(s, p)) {
        return 9999.0;
    }

    double h = s.top_z;

    for (const auto& cut : s.cuts) {
        if (inside_circle(p, cut.center, cut.r)) {
            if (cut.z < h) {
                h = cut.z;
            }
        }
    }

    return h;
}

std::vector<BoundaryEdge> edges_for_patch(const Scene& s, int patch_id) {
    std::vector<BoundaryEdge> out;

    for (const auto& e : s.edges) {
        if (e.inner_patch == patch_id) {
            out.push_back(e.curve);
        }
    }

    return out;
}

bool wall_heights_for_patch(const Scene& s, int patch_id, double expected) {
    bool found = false;

    for (const auto& e : s.edges) {
        if (e.inner_patch == patch_id) {
            found = true;

            double inner_z = patch_z_by_id(s, e.inner_patch);
            double outer_z = patch_z_by_id(s, e.outer_patch);

            if (!near_eq(outer_z - inner_z, expected)) {
                return false;
            }
        }
    }

    return found;
}

int failures = 0;

void check(bool ok, const char* name) {
    if (ok) {
        printf("PASS: %s\n", name);
    } else {
        printf("FAIL: %s\n", name);
        ++failures;
    }
}

int main() {
    Scene s = create_stock_scene();

    Vec2 c{250.0, 250.0};

    apply_circle_cut(s, c, 20.0, -30.0);

    check(s.patches.size() == 2, "outer hole patches");
    check(s.edges.size() == 2, "outer hole edges");
    check(is_closed(edges_for_patch(s, 1)), "outer hole loop closed");

    check(near_eq(height_at_scene(s, c), -30.0), "outer hole center");
    check(near_eq(height_at_scene(s, {250.0, 260.0}), -30.0), "outer hole ring");
    check(near_eq(height_at_scene(s, {250.0, 271.0}), 0.0), "outside outer hole");

    check(wall_heights_for_patch(s, 1, 30.0), "outer hole wall height");

    apply_circle_cut(s, c, 5.0, -40.0);

    check(s.patches.size() == 3, "nested pit patches");
    check(s.edges.size() == 4, "nested pit edges");
    check(is_closed(edges_for_patch(s, 2)), "nested pit loop closed");

    check(near_eq(height_at_scene(s, c), -40.0), "nested pit center");
    check(near_eq(height_at_scene(s, {250.0, 254.0}), -40.0), "nested pit inside");
    check(near_eq(height_at_scene(s, {250.0, 260.0}), -30.0), "outer hole after nested pit");
    check(near_eq(height_at_scene(s, {250.0, 271.0}), 0.0), "outside after nested pit");

    check(wall_heights_for_patch(s, 1, 30.0), "outer wall after nested pit");
    check(wall_heights_for_patch(s, 2, 10.0), "nested wall after nested pit");

    apply_circle_cut(s, c, 5.0, -20.0);

    check(near_eq(height_at_scene(s, c), -40.0), "shallower nested pit does not raise");
    check(wall_heights_for_patch(s, 2, 10.0), "nested wall after shallower cut");

    apply_circle_cut(s, c, 5.0, -50.0);

    check(near_eq(height_at_scene(s, c), -50.0), "deeper nested pit lowers");
    check(wall_heights_for_patch(s, 2, 20.0), "nested wall after deeper cut");

    if (failures == 0) {
        printf("ALL TESTS PASS\n");
    } else {
        printf("FAILURES: %d\n", failures);
    }

    return failures;
}
