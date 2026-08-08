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
    double z;
};

struct Scene {
    double stock_x0;
    double stock_y0;
    double stock_x1;
    double stock_y1;

    double top_z;

    std::vector<CapsuleCut> cuts;
};

bool near_eq(double a, double b) {
    return std::fabs(a - b) <= 1e-7;
}

double dist(Vec2 a, Vec2 b) {
    double dx = b.x - a.x;
    double dy = b.y - a.y;

    return std::sqrt(dx * dx + dy * dy);
}

Vec2 sub(Vec2 a, Vec2 b) {
    return {a.x - b.x, a.y - b.y};
}

double dot(Vec2 a, Vec2 b) {
    return a.x * b.x + a.y * b.y;
}

Vec2 point_at(Vec2 a, Vec2 b, double t) {
    if (t < 0.0) t = 0.0;
    if (t > 1.0) t = 1.0;

    return {a.x + (b.x - a.x) * t,
            a.y + (b.y - a.y) * t};
}

double dist_point_segment(Vec2 p, Vec2 a, Vec2 b) {
    Vec2 ab = sub(b, a);
    Vec2 ap = sub(p, a);

    double len2 = dot(ab, ab);

    double t = 0.0;

    if (len2 > 1e-12) {
        t = dot(ap, ab) / len2;
    }

    if (t < 0.0) t = 0.0;
    if (t > 1.0) t = 1.0;

    Vec2 c = point_at(a, b, t);

    return dist(p, c);
}

bool inside_capsule(Vec2 p, Vec2 a, Vec2 b, double r) {
    return dist_point_segment(p, a, b) <= r + 1e-7;
}

Scene create_stock_scene() {
    Scene s;

    s.stock_x0 = 0.0;
    s.stock_y0 = 0.0;
    s.stock_x1 = 500.0;
    s.stock_y1 = 500.0;

    s.top_z = 0.0;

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

    s.cuts.push_back({a, b, r, z_bottom});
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

    apply_capsule_cut(s, {100.0, 250.0}, {400.0, 250.0}, 5.0, -20.0);
    apply_capsule_cut(s, {250.0, 100.0}, {250.0, 400.0}, 5.0, -30.0);

    check(near_eq(height_at_scene(s, {150.0, 250.0}), -20.0), "first capsule only");
    check(near_eq(height_at_scene(s, {250.0, 150.0}), -30.0), "second capsule only");
    check(near_eq(height_at_scene(s, {250.0, 250.0}), -30.0), "overlap depth");
    check(near_eq(height_at_scene(s, {100.0, 100.0}), 0.0), "outside stock cut");

    apply_capsule_cut(s, {240.0, 240.0}, {260.0, 260.0}, 5.0, -10.0);

    check(near_eq(height_at_scene(s, {250.0, 250.0}), -30.0), "shallower capsule does not raise");
    check(near_eq(height_at_scene(s, {150.0, 250.0}), -20.0), "old capsule remains");

    apply_capsule_cut(s, {245.0, 245.0}, {255.0, 255.0}, 5.0, -40.0);

    check(near_eq(height_at_scene(s, {250.0, 250.0}), -40.0), "deeper capsule lowers");
    check(near_eq(height_at_scene(s, {250.0, 150.0}), -30.0), "second capsule remains");

    if (failures == 0) {
        printf("ALL TESTS PASS\n");
    } else {
        printf("FAILURES: %d\n", failures);
    }

    return failures;
}
