#include <cstdio>
#include <cmath>
#include <vector>

struct Vec2 {
    double x;
    double y;
};

enum CurveType {
    CURVE_ARC
};

struct BoundaryEdge {
    CurveType type;
    Vec2 p1;
    Vec2 p2;
    Vec2 center;
    double radius;
};

struct Hole {
    Vec2 center;
    double radius;
    double z_bottom;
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

BoundaryEdge make_arc(Vec2 p1, Vec2 p2, Vec2 center, double radius) {
    BoundaryEdge e;

    e.type = CURVE_ARC;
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

bool inside_circle(Vec2 p, Vec2 c, double r) {
    return dist(p, c) <= r + 1e-9;
}

double height_at(Vec2 p, const std::vector<Hole>& holes) {
    double h = 0.0;

    for (const auto& hole : holes) {
        if (inside_circle(p, hole.center, hole.radius)) {
            if (hole.z_bottom < h) {
                h = hole.z_bottom;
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
    Vec2 c{100.0, 100.0};
    double r = 2.5;

    std::vector<BoundaryEdge> edges = make_circle_boundary(c, r);

    check(edges.size() == 2, "circle has 2 edges");
    check(is_closed(edges), "circle is closed");

    check(edges[0].type == CURVE_ARC, "edge 0 is arc");
    check(edges[1].type == CURVE_ARC, "edge 1 is arc");

    check(near_vec(edges[0].center, c), "edge 0 center");
    check(near_vec(edges[1].center, c), "edge 1 center");

    check(near_eq(edges[0].radius, r), "edge 0 radius");
    check(near_eq(edges[1].radius, r), "edge 1 radius");

    check(near_eq(dist(edges[0].p1, c), r), "edge 0 start radius");
    check(near_eq(dist(edges[0].p2, c), r), "edge 0 end radius");
    check(near_eq(dist(edges[1].p1, c), r), "edge 1 start radius");
    check(near_eq(dist(edges[1].p2, c), r), "edge 1 end radius");

    std::vector<Hole> holes;

    holes.push_back({c, r, -30.0});

    check(near_eq(height_at(c, holes), -30.0), "hole center height");
    check(near_eq(height_at({102.4, 100.0}, holes), -30.0), "hole near edge inside");
    check(near_eq(height_at({102.6, 100.0}, holes), 0.0), "hole outside");

    holes.push_back({c, r, -40.0});

    check(near_eq(height_at(c, holes), -40.0), "deeper hole overrides");

    holes.push_back({c, r, -20.0});

    check(near_eq(height_at(c, holes), -40.0), "shallower hole does not raise");

    if (failures == 0) {
        printf("ALL TESTS PASS\n");
    } else {
        printf("FAILURES: %d\n", failures);
    }

    return failures;
}
