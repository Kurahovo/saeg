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

struct Scene {
    double stock_x0;
    double stock_y0;
    double stock_x1;
    double stock_y1;

    double top_z;

    bool has_cut;

    Vec2 cut_a;
    Vec2 cut_b;
    double cut_r;
    double cut_z;

    std::vector<SurfacePatch> patches;
    std::vector<TopoEdge> edges;
};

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

Scene make_scene() {
    Scene s;

    s.stock_x0 = 0.0;
    s.stock_y0 = 0.0;
    s.stock_x1 = 500.0;
    s.stock_y1 = 500.0;

    s.top_z = 0.0;

    s.has_cut = true;

    s.cut_a = {100.0, 100.0};
    s.cut_b = {400.0, 400.0};
    s.cut_r = 2.5;
    s.cut_z = -20.0;

    s.patches.push_back({0, s.top_z});
    s.patches.push_back({1, s.cut_z});

    std::vector<BoundaryEdge> boundary = make_capsule_boundary(s.cut_a, s.cut_b, s.cut_r);

    for (const auto& e : boundary) {
        s.edges.push_back({e, 1, 0});
    }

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

double height_at_scene(const Scene& s, Vec2 p) {
    if (!inside_stock(s, p)) {
        return 9999.0;
    }

    if (s.has_cut && inside_capsule(p, s.cut_a, s.cut_b, s.cut_r)) {
        return s.cut_z;
    }

    return s.top_z;
}

std::vector<BoundaryEdge> scene_boundary(const Scene& s) {
    std::vector<BoundaryEdge> out;

    for (const auto& e : s.edges) {
        out.push_back(e.curve);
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
    Scene s = make_scene();

    check(s.patches.size() == 2, "scene has 2 patches");
    check(s.edges.size() == 4, "scene has 4 boundary edges");

    std::vector<BoundaryEdge> boundary = scene_boundary(s);

    check(is_closed(boundary), "scene boundary closed");

    bool ids_ok = true;
    for (const auto& e : s.edges) {
        if (e.inner_patch != 1 || e.outer_patch != 0) {
            ids_ok = false;
        }
    }

    check(ids_ok, "edge patch ids correct");

    bool wall_ok = true;
    for (const auto& e : s.edges) {
        double inner_z = patch_z_by_id(s, e.inner_patch);
        double outer_z = patch_z_by_id(s, e.outer_patch);

        if (!near_eq(outer_z - inner_z, 20.0)) {
            wall_ok = false;
        }
    }

    check(wall_ok, "wall heights correct");

    check(near_eq(height_at_scene(s, {-10.0, 250.0}), 9999.0), "outside stock");
    check(near_eq(height_at_scene(s, {50.0, 50.0}), 0.0), "inside stock outside cut");
    check(near_eq(height_at_scene(s, {100.0, 100.0}), -20.0), "cut start inside");
    check(near_eq(height_at_scene(s, {250.0, 250.0}), -20.0), "diagonal center inside");
    check(near_eq(height_at_scene(s, {251.0, 249.0}), -20.0), "diagonal near inside");
    check(near_eq(height_at_scene(s, {253.0, 247.0}), 0.0), "diagonal outside");

    if (failures == 0) {
        printf("ALL TESTS PASS\n");
    } else {
        printf("FAILURES: %d\n", failures);
    }

    return failures;
}
