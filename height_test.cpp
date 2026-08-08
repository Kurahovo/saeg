#include <cstdio>
#include <cmath>
#include <vector>

struct Vec2 {
    double x;
    double y;
};

struct CapsuleCut {
    Vec2 a;
    Vec2 b;
    double r;
    double z_bottom;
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

bool inside_capsule(Vec2 p, Vec2 a, Vec2 b, double r) {
    return dist_point_segment(p, a, b) <= r + 1e-9;
}

bool near_eq(double a, double b) {
    return std::fabs(a - b) <= 1e-9;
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

double height_at(Vec2 p, const std::vector<CapsuleCut>& cuts) {
    double h = 0.0;

    for (const auto& c : cuts) {
        if (inside_capsule(p, c.a, c.b, c.r)) {
            if (c.z_bottom < h) {
                h = c.z_bottom;
            }
        }
    }

    return h;
}

int main() {
    std::vector<CapsuleCut> cuts;

    cuts.push_back({{0.0, 0.0}, {100.0, 0.0}, 2.5, -20.0});

    check(near_eq(height_at({50.0, 3.0}, cuts), 0.0), "outside first cut");
    check(near_eq(height_at({50.0, 0.0}, cuts), -20.0), "inside first cut");
    check(near_eq(height_at({-2.0, 0.0}, cuts), -20.0), "before start inside");
    check(near_eq(height_at({-3.0, 0.0}, cuts), 0.0), "before start outside");

    cuts.push_back({{0.0, 0.0}, {100.0, 0.0}, 2.5, -35.0});

    check(near_eq(height_at({50.0, 0.0}, cuts), -35.0), "deeper cut overrides");

    cuts.push_back({{0.0, 0.0}, {100.0, 0.0}, 2.5, -10.0});

    check(near_eq(height_at({50.0, 0.0}, cuts), -35.0), "shallower cut does not raise");

    cuts.push_back({{0.0, 0.0}, {100.0, 100.0}, 2.5, -15.0});

    check(near_eq(height_at({50.0, 50.0}, cuts), -15.0), "diagonal cut inside");
    check(near_eq(height_at({53.0, 47.0}, cuts), 0.0), "diagonal cut outside");

    if (failures == 0) {
        printf("ALL TESTS PASS\n");
    } else {
        printf("FAILURES: %d\n", failures);
    }

    return failures;
}
