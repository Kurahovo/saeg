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

Vec2 sub(Vec2 a, Vec2 b) {
    return {a.x - b.x, a.y - b.y};
}

double cross(Vec2 a, Vec2 b) {
    return a.x * b.y - a.y * b.x;
}

double dot(Vec2 a, Vec2 b) {
    return a.x * b.x + a.y * b.y;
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

bool angle_on_arc_ccw(const Arc& arc, double angle) {
    double a0 = norm_angle(arc.a0);
    double a1 = norm_angle(arc.a1);
    double ang = norm_angle(angle);

    double sw = sweep_ccw(a0, a1);

    if (near_eq(sw, TWO_PI)) {
        return true;
    }

    if (a0 < a1) {
        return ang >= a0 - 1e-7 && ang <= a1 + 1e-7;
    }

    return ang >= a0 - 1e-7 || ang <= a1 + 1e-7;
}

bool point_on_arc(Vec2 p, const Arc& arc) {
    double d = dist(p, arc.center);

    if (!near_eq(d, arc.radius)) {
        return false;
    }

    double angle = std::atan2(p.y - arc.center.y, p.x - arc.center.x);

    return angle_on_arc_ccw(arc, angle);
}

bool segment_intersection(Vec2 a, Vec2 b, Vec2 c, Vec2 d, Vec2& out) {
    Vec2 r = sub(b, a);
    Vec2 s = sub(d, c);

    double denom = cross(r, s);

    if (std::fabs(denom) < 1e-12) {
        return false;
    }

    Vec2 ac = sub(c, a);

    double t = cross(ac, s) / denom;
    double u = cross(ac, r) / denom;

    if (t < -1e-7 || t > 1.0 + 1e-7) {
        return false;
    }

    if (u < -1e-7 || u > 1.0 + 1e-7) {
        return false;
    }

    if (t < 0.0) t = 0.0;
    if (t > 1.0) t = 1.0;

    out.x = a.x + r.x * t;
    out.y = a.y + r.y * t;

    return true;
}

bool segment_circle_intersections(Vec2 a, Vec2 b, Vec2 c, double r, std::vector<Vec2>& out) {
    Vec2 ab = sub(b, a);

    double len2 = dot(ab, ab);

    if (len2 < 1e-12) {
        if (near_eq(dist(a, c), r)) {
            out.push_back(a);
            return true;
        }

        return false;
    }

    Vec2 ac = sub(c, a);

    double t = dot(ac, ab) / len2;

    Vec2 closest;
    closest.x = a.x + ab.x * t;
    closest.y = a.y + ab.y * t;

    double dist2 = dot(sub(closest, c), sub(closest, c));

    double r2 = r * r;

    if (dist2 > r2 + 1e-7) {
        return false;
    }

    double diff = r2 - dist2;

    if (diff < 0.0) {
        diff = 0.0;
    }

    double offset = std::sqrt(diff);
    double len = std::sqrt(len2);

    double dt = offset / len;

    double t1 = t - dt;
    double t2 = t + dt;

    auto add_point = [&](double tt) {
        if (tt < -1e-7 || tt > 1.0 + 1e-7) {
            return;
        }

        if (tt < 0.0) tt = 0.0;
        if (tt > 1.0) tt = 1.0;

        Vec2 p;
        p.x = a.x + ab.x * tt;
        p.y = a.y + ab.y * tt;

        out.push_back(p);
    };

    if (std::fabs(t1 - t2) <= 1e-7) {
        add_point(t1);
    } else {
        add_point(t1);
        add_point(t2);
    }

    return !out.empty();
}

bool has_point_near(const std::vector<Vec2>& points, Vec2 expected) {
    for (const auto& p : points) {
        if (near_vec(p, expected)) {
            return true;
        }
    }

    return false;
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
    Vec2 p;

    bool hit1 = segment_intersection({0.0, 0.0}, {10.0, 10.0}, {0.0, 10.0}, {10.0, 0.0}, p);

    check(hit1, "segment intersection exists");
    check(near_vec(p, {5.0, 5.0}), "segment intersection point");

    bool hit2 = segment_intersection({0.0, 0.0}, {10.0, 0.0}, {0.0, 1.0}, {10.0, 1.0}, p);

    check(!hit2, "parallel segments no intersection");

    std::vector<Vec2> pts;

    bool hit3 = segment_circle_intersections({0.0, 0.0}, {10.0, 0.0}, {5.0, 0.0}, 2.0, pts);

    check(hit3, "segment circle intersection exists");
    check(pts.size() == 2, "segment circle two points");
    check(has_point_near(pts, {3.0, 0.0}), "segment circle left point");
    check(has_point_near(pts, {7.0, 0.0}), "segment circle right point");

    pts.clear();

    bool hit4 = segment_circle_intersections({0.0, 2.0}, {10.0, 2.0}, {5.0, 0.0}, 2.0, pts);

    check(hit4, "tangent intersection exists");
    check(pts.size() == 1, "tangent one point");
    check(has_point_near(pts, {5.0, 2.0}), "tangent point");

    pts.clear();

    bool hit5 = segment_circle_intersections({0.0, 5.0}, {10.0, 5.0}, {5.0, 0.0}, 2.0, pts);

    check(!hit5, "outside segment circle no intersection");

    pts.clear();

    segment_circle_intersections({0.0, 1.0}, {10.0, 1.0}, {5.0, 0.0}, 2.0, pts);

    Arc top;
    top.center = {5.0, 0.0};
    top.radius = 2.0;
    top.a0 = 0.0;
    top.a1 = PI;

    Arc bottom;
    bottom.center = {5.0, 0.0};
    bottom.radius = 2.0;
    bottom.a0 = PI;
    bottom.a1 = 0.0;

    int top_count = 0;
    int bottom_count = 0;

    for (const auto& q : pts) {
        if (point_on_arc(q, top)) {
            ++top_count;
        }

        if (point_on_arc(q, bottom)) {
            ++bottom_count;
        }
    }

    check(pts.size() == 2, "arc filter base points");
    check(top_count == 2, "top arc keeps points");
    check(bottom_count == 0, "bottom arc rejects points");

    if (failures == 0) {
        printf("ALL TESTS PASS\n");
    } else {
        printf("FAILURES: %d\n", failures);
    }

    return failures;
}
