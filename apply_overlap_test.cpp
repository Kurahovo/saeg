#include <cstdio>
#include <cmath>
#include <vector>

struct Vec2 {
    double x;
    double y;
};

struct Arc {
    Vec2 center;
    double radius;
    double a0;
    double a1;
};

struct SurfacePatch {
    int id;
    double z;
};

struct TopoEdge {
    Arc curve;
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

const double PI = std::acos(-1.0);
const double TWO_PI = 2.0 * PI;

bool near_eq(double a, double b) {
    return std::fabs(a - b) <= 1e-7;
}

bool near_vec(Vec2 a, Vec2 b) {
    return near_eq(a.x, b.x) && near_eq(a.y, b.y);
}

double dist(Vec2 a, Vec2 b) {
    double dx = b.x - a.x;
    double dy = b.y - a.y;

    return std::sqrt(dx * dx + dy * dy);
}

double norm_angle(double a) {
    a = std::fmod(a, TWO_PI);

    if (a < 0.0) {
        a += TWO_PI;
    }

    return a;
}

double sweep_ccw(double a0, double a1) {
    a0 = norm_angle(a0);
    a1 = norm_angle(a1);

    if (near_eq(a0, a1)) {
        return TWO_PI;
    }

    if (a1 > a0) {
        return a1 - a0;
    }

    return TWO_PI - (a0 - a1);
}

Vec2 point_at_angle(Vec2 center, double radius, double angle) {
    angle = norm_angle(angle);

    return {center.x + radius * std::cos(angle),
            center.y + radius * std::sin(angle)};
}

Vec2 arc_start(const Arc& arc) {
    return point_at_angle(arc.center, arc.radius, arc.a0);
}

Vec2 arc_end(const Arc& arc) {
    return point_at_angle(arc.center, arc.radius, arc.a1);
}

double arc_mid_angle(const Arc& arc) {
    double sw = sweep_ccw(arc.a0, arc.a1);

    return norm_angle(arc.a0 + sw * 0.5);
}

Vec2 arc_mid(const Arc& arc) {
    return point_at_angle(arc.center, arc.radius, arc_mid_angle(arc));
}

Arc make_arc_ccw(Vec2 center, double radius, Vec2 start, Vec2 end) {
    Arc arc;

    arc.center = center;
    arc.radius = radius;

    arc.a0 = std::atan2(start.y - center.y, start.x - center.x);
    arc.a1 = std::atan2(end.y - center.y, end.x - center.x);

    return arc;
}

std::vector<Arc> make_circle_arcs(Vec2 c, double r) {
    std::vector<Arc> arcs;

    Arc top;
    top.center = c;
    top.radius = r;
    top.a0 = 0.0;
    top.a1 = PI;

    Arc bottom;
    bottom.center = c;
    bottom.radius = r;
    bottom.a0 = PI;
    bottom.a1 = 0.0;

    arcs.push_back(top);
    arcs.push_back(bottom);

    return arcs;
}

bool circle_intersections(Vec2 c0, double r0, Vec2 c1, double r1, Vec2& p0, Vec2& p1) {
    double d = dist(c0, c1);

    if (d > r0 + r1 + 1e-9) {
        return false;
    }

    if (d < std::fabs(r0 - r1) - 1e-9) {
        return false;
    }

    if (d < 1e-12) {
        return false;
    }

    double a = (r0 * r0 - r1 * r1 + d * d) / (2.0 * d);

    double h2 = r0 * r0 - a * a;

    if (h2 < 0.0) {
        h2 = 0.0;
    }

    double h = std::sqrt(h2);

    Vec2 dir;
    dir.x = (c1.x - c0.x) / d;
    dir.y = (c1.y - c0.y) / d;

    Vec2 pm;
    pm.x = c0.x + dir.x * a;
    pm.y = c0.y + dir.y * a;

    Vec2 perp;
    perp.x = -dir.y;
    perp.y = dir.x;

    p0.x = pm.x + perp.x * h;
    p0.y = pm.y + perp.y * h;

    p1.x = pm.x - perp.x * h;
    p1.y = pm.y - perp.y * h;

    return true;
}

bool point_inside_circle(Vec2 p, Vec2 c, double r) {
    return dist(p, c) <= r + 1e-7;
}

bool arc_mid_outside_circle(const Arc& arc, Vec2 other_center, double other_radius) {
    Vec2 m = arc_mid(arc);

    return dist(m, other_center) > other_radius + 1e-7;
}

bool arc_mid_inside_circle(const Arc& arc, Vec2 other_center, double other_radius) {
    Vec2 m = arc_mid(arc);

    return dist(m, other_center) <= other_radius + 1e-7;
}

bool circle_union_boundary(Vec2 c0, double r0, Vec2 c1, double r1, std::vector<Arc>& out) {
    Vec2 p0;
    Vec2 p1;

    if (!circle_intersections(c0, r0, c1, r1, p0, p1)) {
        return false;
    }

    Arc a0 = make_arc_ccw(c0, r0, p0, p1);
    Arc a1 = make_arc_ccw(c1, r1, p1, p0);

    if (arc_mid_outside_circle(a0, c1, r1) &&
        arc_mid_outside_circle(a1, c0, r0)) {
        out.push_back(a0);
        out.push_back(a1);
        return true;
    }

    Arc b0 = make_arc_ccw(c0, r0, p1, p0);
    Arc b1 = make_arc_ccw(c1, r1, p0, p1);

    if (arc_mid_outside_circle(b0, c1, r1) &&
        arc_mid_outside_circle(b1, c0, r0)) {
        out.push_back(b0);
        out.push_back(b1);
        return true;
    }

    return false;
}

Arc choose_arc_by_inside(Vec2 center, double radius, Vec2 p0, Vec2 p1, Vec2 other_center, double other_radius, bool want_inside) {
    Arc a = make_arc_ccw(center, radius, p0, p1);
    Arc b = make_arc_ccw(center, radius, p1, p0);

    bool a_inside = arc_mid_inside_circle(a, other_center, other_radius);
    bool b_inside = arc_mid_inside_circle(b, other_center, other_radius);

    if (want_inside) {
        if (a_inside) return a;
        return b;
    }

    if (!a_inside) return a;
    return b;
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

int find_partial_overlap(const Scene& s, Vec2 center, double r) {
    for (std::size_t i = 0; i < s.cuts.size(); ++i) {
        Vec2 p0;
        Vec2 p1;

        if (circle_intersections(s.cuts[i].center, s.cuts[i].r, center, r, p0, p1)) {
            return static_cast<int>(i);
        }
    }

    return -1;
}

void add_simple_circle_hole(Scene& s, Vec2 center, double r, double z_bottom) {
    if (z_bottom >= s.top_z) {
        return;
    }

    CircleCut cut;

    cut.center = center;
    cut.r = r;
    cut.z = z_bottom;
    cut.patch_id = s.next_patch_id++;

    s.cuts.push_back(cut);
    s.patches.push_back({cut.patch_id, z_bottom});

    std::vector<Arc> arcs = make_circle_arcs(center, r);

    for (const auto& arc : arcs) {
        s.edges.push_back({arc, cut.patch_id, 0});
    }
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

    int overlap = find_partial_overlap(s, center, r);

    if (overlap >= 0) {
        CircleCut old = s.cuts[overlap];

        if (z_bottom >= old.z) {
            return;
        }

        std::vector<TopoEdge> kept;

        for (const auto& e : s.edges) {
            bool is_old_top_edge =
                e.inner_patch == old.patch_id &&
                e.outer_patch == 0;

            if (!is_old_top_edge) {
                kept.push_back(e);
            }
        }

        s.edges = kept;

        CircleCut cut;

        cut.center = center;
        cut.r = r;
        cut.z = z_bottom;
        cut.patch_id = s.next_patch_id++;

        s.cuts.push_back(cut);
        s.patches.push_back({cut.patch_id, z_bottom});

        std::vector<Arc> top_arcs;

        bool built = circle_union_boundary(old.center, old.r, center, r, top_arcs);

        if (built) {
            for (const auto& arc : top_arcs) {
                int inner_patch = old.patch_id;

                if (near_vec(arc.center, center)) {
                    inner_patch = cut.patch_id;
                }

                s.edges.push_back({arc, inner_patch, 0});
            }
        }

        Vec2 p0;
        Vec2 p1;

        if (circle_intersections(old.center, old.r, center, r, p0, p1)) {
            Arc internal_edge = choose_arc_by_inside(center, r, p0, p1, old.center, old.r, true);

            s.edges.push_back({internal_edge, cut.patch_id, old.patch_id});
        }

        return;
    }

    add_simple_circle_hole(s, center, r, z_bottom);
}

double height_at_scene(const Scene& s, Vec2 p) {
    if (!inside_stock(s, p)) {
        return 9999.0;
    }

    double h = s.top_z;

    for (const auto& cut : s.cuts) {
        if (point_inside_circle(p, cut.center, cut.r)) {
            if (cut.z < h) {
                h = cut.z;
            }
        }
    }

    return h;
}

std::vector<Arc> edges_with_outer(const Scene& s, int outer_patch) {
    std::vector<Arc> out;

    for (const auto& e : s.edges) {
        if (e.outer_patch == outer_patch) {
            out.push_back(e.curve);
        }
    }

    return out;
}

bool is_closed(const std::vector<Arc>& arcs) {
    if (arcs.empty()) {
        return false;
    }

    for (std::size_t i = 0; i < arcs.size(); ++i) {
        std::size_t j = (i + 1) % arcs.size();

        if (!near_vec(arc_end(arcs[i]), arc_start(arcs[j]))) {
            return false;
        }
    }

    return true;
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

    Vec2 shallow_center{245.0, 250.0};
    Vec2 deep_center{252.0, 250.0};

    double r = 10.0;

    apply_circle_cut(s, shallow_center, r, -30.0);

    check(s.patches.size() == 2, "first simple hole patches");
    check(s.edges.size() == 2, "first simple hole edges");
    check(near_eq(height_at_scene(s, shallow_center), -30.0), "first hole height");

    apply_circle_cut(s, deep_center, r, -40.0);

    check(s.patches.size() == 3, "after overlap patches");
    check(s.edges.size() == 3, "after overlap edges");

    std::vector<Arc> top_loop = edges_with_outer(s, 0);

    check(top_loop.size() == 2, "top loop size");
    check(is_closed(top_loop), "top loop closed");

    check(near_eq(height_at_scene(s, {238.0, 250.0}), -30.0), "shallow only height");
    check(near_eq(height_at_scene(s, {260.0, 250.0}), -40.0), "deep only height");
    check(near_eq(height_at_scene(s, {248.5, 250.0}), -40.0), "overlap height");
    check(near_eq(height_at_scene(s, {250.0, 265.0}), 0.0), "outside height");

    check(count_wall_height(s, 30.0) == 1, "wall 30 count");
    check(count_wall_height(s, 40.0) == 1, "wall 40 count");
    check(count_wall_height(s, 10.0) == 1, "wall 10 count");

    if (failures == 0) {
        printf("ALL TESTS PASS\n");
    } else {
        printf("FAILURES: %d\n", failures);
    }

    return failures;
}
