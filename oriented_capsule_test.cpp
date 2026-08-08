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

struct Curve {
    CurveType type;

    Vec2 p1;
    Vec2 p2;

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
    Curve curve;
    int inner_patch;
    int outer_patch;
};

struct CapsuleCut {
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
    std::vector<CapsuleCut> cuts;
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

Vec2 point_at_angle(Vec2 center, double radius, double angle) {
    angle = norm_angle(angle);

    return {center.x + radius * std::cos(angle),
            center.y + radius * std::sin(angle)};
}

Curve make_line(Vec2 p1, Vec2 p2) {
    Curve c;

    c.type = CURVE_LINE;

    c.p1 = p1;
    c.p2 = p2;

    c.center = {0.0, 0.0};
    c.radius = 0.0;

    c.a0 = 0.0;
    c.a1 = 0.0;

    return c;
}

Curve make_arc(Vec2 center, double radius, Vec2 start, Vec2 end) {
    Curve c;

    c.type = CURVE_ARC;

    c.p1 = start;
    c.p2 = end;

    c.center = center;
    c.radius = radius;

    c.a0 = std::atan2(start.y - center.y, start.x - center.x);
    c.a1 = std::atan2(end.y - center.y, end.x - center.x);

    return c;
}

Vec2 curve_start(const Curve& c) {
    if (c.type == CURVE_LINE) {
        return c.p1;
    }

    return point_at_angle(c.center, c.radius, c.a0);
}

Vec2 curve_end(const Curve& c) {
    if (c.type == CURVE_LINE) {
        return c.p2;
    }

    return point_at_angle(c.center, c.radius, c.a1);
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

bool inside_capsule(Vec2 p, Vec2 a, Vec2 b, double r) {
    return dist_point_segment(p, a, b) <= r + 1e-9;
}

std::vector<Curve> make_capsule_curves(Vec2 a, Vec2 b, double r) {
    std::vector<Curve> curves;

    double dx = b.x - a.x;
    double dy = b.y - a.y;

    double len = std::sqrt(dx * dx + dy * dy);

    if (len < 1e-12) {
        Vec2 p1{a.x + r, a.y};
        Vec2 p2{a.x - r, a.y};

        curves.push_back(make_arc(a, r, p1, p2));
        curves.push_back(make_arc(a, r, p2, p1));

        return curves;
    }

    Vec2 n;
    n.x = -dy / len;
    n.y = dx / len;

    Vec2 a1{a.x + n.x * r, a.y + n.y * r};
    Vec2 b1{b.x + n.x * r, b.y + n.y * r};

    Vec2 b2{b.x - n.x * r, b.y - n.y * r};
    Vec2 a2{a.x - n.x * r, a.y - n.y * r};

    curves.push_back(make_line(a2, b2));
    curves.push_back(make_arc(b, r, b2, b1));
    curves.push_back(make_line(b1, a1));
    curves.push_back(make_arc(a, r, a1, a2));

    return curves;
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

void apply_capsule_cut(Scene& s, Vec2 a, Vec2 b, double r, double z_bottom) {
    if (z_bottom >= s.top_z) {
        return;
    }

    CapsuleCut cut;

    cut.a = a;
    cut.b = b;
    cut.r = r;
    cut.z = z_bottom;
    cut.patch_id = s.next_patch_id++;

    s.cuts.push_back(cut);
    s.patches.push_back({cut.patch_id, z_bottom});

    std::vector<Curve> curves = make_capsule_curves(a, b, r);

    for (const auto& curve : curves) {
        s.edges.push_back({curve, cut.patch_id, 0});
    }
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

bool is_closed(const std::vector<Curve>& curves) {
    if (curves.empty()) {
        return false;
    }

    for (std::size_t i = 0; i < curves.size(); ++i) {
        std::size_t j = (i + 1) % curves.size();

        if (!near_vec(curve_end(curves[i]), curve_start(curves[j]))) {
            return false;
        }
    }

    return true;
}

std::vector<Curve> edges_for_patch(const Scene& s, int patch_id) {
    std::vector<Curve> out;

    for (const auto& e : s.edges) {
        if (e.inner_patch == patch_id) {
            out.push_back(e.curve);
        }
    }

    return out;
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

    Vec2 a{100.0, 100.0};
    Vec2 b{400.0, 400.0};

    double r = 2.5;

    apply_capsule_cut(s, a, b, r, -20.0);

    check(s.patches.size() == 2, "capsule patches");
    check(s.edges.size() == 4, "capsule edges");

    std::vector<Curve> loop = edges_for_patch(s, 1);

    check(is_closed(loop), "capsule loop closed");

    check(near_eq(height_at_scene(s, {250.0, 250.0}), -20.0), "capsule center height");
    check(near_eq(height_at_scene(s, {251.0, 249.0}), -20.0), "capsule near inside");
    check(near_eq(height_at_scene(s, {253.0, 247.0}), 0.0), "capsule outside");

    check(count_wall_height(s, 20.0) == 4, "capsule wall height count");

    if (failures == 0) {
        printf("ALL TESTS PASS\n");
    } else {
        printf("FAILURES: %d\n", failures);
    }

    return failures;
}
