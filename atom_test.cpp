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

enum AtomType {
    ATOM_LINE,
    ATOM_CIRCLE
};

struct BoundaryEdge {
    CurveType type;
    Vec2 p1;
    Vec2 p2;
    Vec2 center;
    double radius;
};

struct RemovalAtom {
    AtomType type;
    Vec2 a;
    Vec2 b;
    double radius;
    double z_bottom;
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

bool inside_atom(Vec2 p, const RemovalAtom& atom) {
    if (atom.type == ATOM_LINE) {
        return inside_capsule(p, atom.a, atom.b, atom.radius);
    }

    return inside_circle(p, atom.a, atom.radius);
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

std::vector<BoundaryEdge> make_atom_boundary(const RemovalAtom& atom) {
    if (atom.type == ATOM_LINE) {
        return make_capsule_boundary(atom.a, atom.b, atom.radius);
    }

    return make_circle_boundary(atom.a, atom.radius);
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

double height_at(Vec2 p, const std::vector<RemovalAtom>& atoms) {
    double h = 0.0;

    for (const auto& atom : atoms) {
        if (inside_atom(p, atom)) {
            if (atom.z_bottom < h) {
                h = atom.z_bottom;
            }
        }
    }

    return h;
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
    RemovalAtom line_atom;
    line_atom.type = ATOM_LINE;
    line_atom.a = {0.0, 0.0};
    line_atom.b = {100.0, 0.0};
    line_atom.radius = 2.5;
    line_atom.z_bottom = -20.0;

    RemovalAtom circle_atom;
    circle_atom.type = ATOM_CIRCLE;
    circle_atom.a = {200.0, 100.0};
    circle_atom.b = {200.0, 100.0};
    circle_atom.radius = 2.5;
    circle_atom.z_bottom = -30.0;

    std::vector<BoundaryEdge> line_boundary = make_atom_boundary(line_atom);
    std::vector<BoundaryEdge> circle_boundary = make_atom_boundary(circle_atom);

    check(line_boundary.size() == 4, "line atom boundary size");
    check(is_closed(line_boundary), "line atom boundary closed");

    check(circle_boundary.size() == 2, "circle atom boundary size");
    check(is_closed(circle_boundary), "circle atom boundary closed");

    std::vector<RemovalAtom> atoms;

    atoms.push_back(line_atom);
    atoms.push_back(circle_atom);

    check(near_eq(height_at({50.0, 0.0}, atoms), -20.0), "line atom inside");
    check(near_eq(height_at({50.0, 3.0}, atoms), 0.0), "line atom outside");

    check(near_eq(height_at({200.0, 100.0}, atoms), -30.0), "circle atom inside");
    check(near_eq(height_at({202.6, 100.0}, atoms), 0.0), "circle atom outside");

    atoms.push_back({ATOM_LINE, {0.0, 0.0}, {100.0, 0.0}, 2.5, -35.0});

    check(near_eq(height_at({50.0, 0.0}, atoms), -35.0), "deeper line atom overrides");

    atoms.push_back({ATOM_LINE, {0.0, 0.0}, {100.0, 0.0}, 2.5, -10.0});

    check(near_eq(height_at({50.0, 0.0}, atoms), -35.0), "shallower line atom does not raise");

    if (failures == 0) {
        printf("ALL TESTS PASS\n");
    } else {
        printf("FAILURES: %d\n", failures);
    }

    return failures;
}
