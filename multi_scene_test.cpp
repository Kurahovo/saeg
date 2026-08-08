#include <cstdio>
#include <cmath>
#include <vector>

struct Vec2 {
    double x;
    double y;
};

enum CurveType {
    CURVE_LINE,
    CURVE_ARC
};

enum CutType {
    CUT_CAPSULE,
    CUT_CIRCLE
};

struct BoundaryEdge {
    CurveType type;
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

struct CutFeature {
    CutType type;
    Vec2 a;
    Vec2 b;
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
    std::vector<CutFeature> cuts;
};

double dist(Vec2 a, Vec2 b) {
    double dx = b.x - a.x;
    double dy = b.y - a.y;

    return std::sqrt(dx * dx + dy * dy);
}

double dist_point_segment(Vec2 p, Vec2 a, Vec2 b) {
    double abx = b.x - a.x;
    double aby = b.y - a.y;

    double apx = p.x - a.x;
    double apy = p.y - a.y;

    double len2 = abx * abx + aby * aby;

    double t = 0.0;
    if (len2 > 1e-12) {
        t = (apx * abx + apy * aby) / len2;
    }

    if (t < 0.0) t = 0.0;
    if (t > 1.0) t = 1.0;

    double cx = a.x + abx * t;
    double cy = a.y + aby * t;

    double dx = p.x - cx;
    double dy = p.y - cy;

    return std::sqrt(dx * dx + dy * dy);
}

bool near_eq(double a, double b) {
    return std::fabs(a - b) <= 1e-9;
}

bool near_vec(Vec2 a, Vec2 b) {
    return near_eq(a.x, b.x) && near_eq(a.y, b.y);
}

bool inside_capsule(Vec2 p, Vec2 a, Vec2 b, double r) {
    return dist_point_segment(p, a, b) <= r + 1e-9;
}

bool inside_circle(Vec2 p, Vec2 c, double r) {
    return dist(p, c) <= r + 1e-9;
}

BoundaryEdge make_line(Vec2 p1, Vec2 p2) {
    BoundaryEdge e;

    e.type = CURVE_LINE;
    e.p1 = p1;
    e.p2 = p2;

    e.center.x = 0.0;
    e.center.y = 0.0;

    e.radius = 0.0;

    return e;
}

BoundaryEdge make_arc(Vec2 p1, Vec2 p2, Vec2 center, double radius) {
    BoundaryEdge e;

    e.type = CURVE_ARC;
    e.p1 = p1;
    e.p2 = p2;
    e.center = center;
    e.radius = radius;

    return e;
}

std::vector<BoundaryEdge> make_capsule_boundary(Vec2 a, Vec2 b, double r) {
    std::vector<BoundaryEdge> edges;

    double dx = b.x - a.x;
    double dy = b.y - a.y;

    double len = std::sqrt(dx * dx + dy * dy);

    if (len < 1e-12) {
        Vec2 p1{a.x + r, a.y};
        Vec2 p2{a.x - r, a.y};

        edges.push_back(make_arc(p1, p2, a, r));
        edges.push_back(make_arc(p2, p1, a, r));

        return edges;
    }

    double nx = -dy / len;
    double ny = dx / len;

    Vec2 a1{a.x + nx * r, a.y + ny * r};
    Vec2 b1{b.x + nx * r, b.y + ny * r};

    Vec2 b2{b.x - nx * r, b.y - ny * r};
    Vec2 a2{a.x - nx * r, a.y - ny * r};

    edges.push_back(make_line(a1, b1));
    edges.push_back(make_arc(b1, b2, b, r));
    edges.push_back(make_line(b2, a2));
    edges.push_back(make_arc(a2, a1, a, r));

    return edges;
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

bool inside_cut(Vec2 p, const CutFeature& cut) {
    if (cut.type == CUT_CAPSULE) {
        return inside_capsule(p, cut.a, cut.b, cut.r);
    }

    return inside_circle(p, cut.a, cut.r);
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

bool same_cut(const CutFeature& cut, CutType type, Vec2 a, Vec2 b, double r) {
    if (cut.type != type) {
        return false;
    }

    if (!near_eq(cut.r, r)) {
        return false;
    }

    if (type == CUT_CAPSULE) {
        return near_vec(cut.a, a) && near_vec(cut.b, b);
    }

    return near_vec(cut.a, a);
}

int find_cut_index(const Scene& s, CutType type, Vec2 a, Vec2 b, double r) {
    for (std::size_t i = 0; i < s.cuts.size(); ++i) {
        if (same_cut(s.cuts[i], type, a, b, r)) {
            return static_cast<int>(i);
        }
    }

    return -1;
}

void apply_capsule_cut(Scene& s, Vec2 a, Vec2 b, double r, double z_bottom) {
    int idx = find_cut_index(s, CUT_CAPSULE, a, b, r);

    if (idx >= 0) {
        if (z_bottom < s.cuts[idx].z) {
            s.cuts[idx].z = z_bottom;
            update_patch_z(s, s.cuts[idx].patch_id, z_bottom);
        }

        return;
    }

    CutFeature cut;

    cut.type = CUT_CAPSULE;
    cut.a = a;
    cut.b = b;
    cut.r = r;
    cut.z = z_bottom;
    cut.patch_id = s.next_patch_id++;

    s.cuts.push_back(cut);
    s.patches.push_back({cut.patch_id, z_bottom});

    std::vector<BoundaryEdge> boundary = make_capsule_boundary(a, b, r);

    for (const auto& e : boundary) {
        s.edges.push_back({e, cut.patch_id, 0});
    }
}

void apply_circle_cut(Scene& s, Vec2 center, double r, double z_bottom) {
    int idx = find_cut_index(s, CUT_CIRCLE, center, center, r);

    if (idx >= 0) {
        if (z_bottom < s.cuts[idx].z) {
            s.cuts[idx].z = z_bottom;
            update_patch_z(s, s.cuts[idx].patch_id, z_bottom);
        }

        return;
    }

    CutFeature cut;

    cut.type = CUT_CIRCLE;
    cut.a = center;
    cut.b = center;
    cut.r = r;
    cut.z = z_bottom;
    cut.patch_id = s.next_patch_id++;

    s.cuts.push_back(cut);
    s.patches.push_back({cut.patch_id, z_bottom});

    std::vector<BoundaryEdge> boundary = make_circle_boundary(center, r);

    for (const auto& e : boundary) {
        s.edges.push_back({e, cut.patch_id, 0});
    }
}

double height_at_scene(const Scene& s, Vec2 p) {
    if (!inside_stock(s, p)) {
        return 9999.0;
    }

    double h = s.top_z;

    for (const auto& cut : s.cuts) {
        if (inside_cut(p, cut)) {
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

    Vec2 p_capsule{250.0, 250.0};
    Vec2 p_circle{250.0, 100.0};
    Vec2 p_outside{50.0, 50.0};

    check(near_eq(height_at_scene(s, p_capsule), 0.0), "stock initial height");

    apply_capsule_cut(s, {100.0, 100.0}, {400.0, 400.0}, 2.5, -20.0);

    check(s.patches.size() == 2, "after capsule patches");
    check(s.edges.size() == 4, "after capsule edges");
    check(is_closed(edges_for_patch(s, 1)), "capsule loop closed");
    check(near_eq(height_at_scene(s, p_capsule), -20.0), "capsule height");

    apply_circle_cut(s, {250.0, 100.0}, 2.5, -30.0);

    check(s.patches.size() == 3, "after circle patches");
    check(s.edges.size() == 6, "after circle edges");
    check(is_closed(edges_for_patch(s, 2)), "circle loop closed");
    check(near_eq(height_at_scene(s, p_circle), -30.0), "circle height");
    check(near_eq(height_at_scene(s, p_outside), 0.0), "outside features");

    apply_capsule_cut(s, {100.0, 100.0}, {400.0, 400.0}, 2.5, -40.0);

    check(s.patches.size() == 3, "deeper capsule patches");
    check(s.edges.size() == 6, "deeper capsule edges");
    check(near_eq(height_at_scene(s, p_capsule), -40.0), "deeper capsule height");
    check(near_eq(height_at_scene(s, p_circle), -30.0), "hole remains after deeper capsule");

    apply_circle_cut(s, {250.0, 100.0}, 2.5, -10.0);

    check(near_eq(height_at_scene(s, p_circle), -30.0), "shallower circle height");

    if (failures == 0) {
        printf("ALL TESTS PASS\n");
    } else {
        printf("FAILURES: %d\n", failures);
    }

    return failures;
}
