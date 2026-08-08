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
    Vec2 a{0.0, 0.0};
    Vec2 b{100.0, 0.0};

    double r = 2.5;

    std::vector<BoundaryEdge> edges = make_capsule_boundary(a, b, r);

    check(edges.size() == 4, "capsule has 4 edges");
    check(is_closed(edges), "capsule loop is closed");

    check(edges[0].type == CURVE_LINE, "edge 0 is line");
    check(edges[1].type == CURVE_ARC, "edge 1 is arc");
    check(edges[2].type == CURVE_LINE, "edge 2 is line");
    check(edges[3].type == CURVE_ARC, "edge 3 is arc");

    check(near_eq(dist_point_segment(edges[0].p1, a, b), r), "line 1 start offset");
    check(near_eq(dist_point_segment(edges[0].p2, a, b), r), "line 1 end offset");

    check(near_eq(dist_point_segment(edges[2].p1, a, b), r), "line 2 start offset");
    check(near_eq(dist_point_segment(edges[2].p2, a, b), r), "line 2 end offset");

    check(near_vec(edges[1].center, b), "arc 1 center at end");
    check(near_vec(edges[3].center, a), "arc 2 center at start");

    check(near_eq(edges[1].radius, r), "arc 1 radius");
    check(near_eq(edges[3].radius, r), "arc 2 radius");

    if (failures == 0) {
        printf("ALL TESTS PASS\n");
    } else {
        printf("FAILURES: %d\n", failures);
    }

    return failures;
}
