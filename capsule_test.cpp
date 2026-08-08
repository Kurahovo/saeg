#include <cstdio>
#include <cmath>

struct Vec2 {
    double x;
    double y;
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

    check(inside_capsule({50.0, 0.0}, a, b, r), "center");
    check(inside_capsule({50.0, 2.4}, a, b, r), "side inside");
    check(!inside_capsule({50.0, 2.6}, a, b, r), "side outside");

    check(inside_capsule({0.0, 0.0}, a, b, r), "start center");
    check(inside_capsule({100.0, 0.0}, a, b, r), "end center");

    check(inside_capsule({-2.4, 0.0}, a, b, r), "before start inside");
    check(!inside_capsule({-2.6, 0.0}, a, b, r), "before start outside");

    check(inside_capsule({102.4, 0.0}, a, b, r), "after end inside");
    check(!inside_capsule({102.6, 0.0}, a, b, r), "after end outside");

    Vec2 c{0.0, 0.0};
    Vec2 d{100.0, 100.0};

    check(inside_capsule({50.0, 50.0}, c, d, r), "diagonal center");
    check(inside_capsule({51.0, 49.0}, c, d, r), "diagonal inside");
    check(!inside_capsule({53.0, 47.0}, c, d, r), "diagonal outside");

    if (failures == 0) {
        printf("ALL TESTS PASS\n");
    } else {
        printf("FAILURES: %d\n", failures);
    }

    return failures;
}
