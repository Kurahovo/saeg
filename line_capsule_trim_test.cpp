#include <cstdio>
#include <cmath>
#include <vector>
#include <algorithm>

struct Vec2 {
    double x;
    double y;
};

struct Segment {
    Vec2 a;
    Vec2 b;
};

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

double dot(Vec2 a, Vec2 b) {
    return a.x * b.x + a.y * b.y;
}

double cross(Vec2 a, Vec2 b) {
    return a.x * b.y - a.y * b.x;
}

Vec2 point_at(const Segment& s, double t) {
    if (t < 0.0) t = 0.0;
    if (t > 1.0) t = 1.0;

    return {s.a.x + (s.b.x - s.a.x) * t,
            s.a.y + (s.b.y - s.a.y) * t};
}

double segment_param(const Segment& s, Vec2 p) {
    Vec2 ab = sub(s.b, s.a);

    double len2 = dot(ab, ab);

    if (len2 < 1e-12) {
        return 0.0;
    }

    double t = dot(sub(p, s.a), ab) / len2;

    if (t < 0.0) t = 0.0;
    if (t > 1.0) t = 1.0;

    return t;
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

    Vec2 c = point_at({a, b}, t);

    return dist(p, c);
}

bool inside_capsule(Vec2 p, Vec2 a, Vec2 b, double r) {
    return dist_point_segment(p, a, b) <= r + 1e-7;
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

    Vec2 closest = point_at({a, b}, t);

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

        out.push_back(point_at({a, b}, tt));
    };

    if (std::fabs(t1 - t2) <= 1e-7) {
        add_point(t1);
    } else {
        add_point(t1);
        add_point(t2);
    }

    return !out.empty();
}

void add_param_for_point(std::vector<double>& params, const Segment& s, Vec2 p) {
    double t = segment_param(s, p);

    if (t > 1e-7 && t < 1.0 - 1e-7) {
        params.push_back(t);
    }
}

std::vector<double> intersect_segment_capsule_boundary(const Segment& s, Vec2 a, Vec2 b, double r) {
    std::vector<double> params;

    double len = dist(a, b);

    if (len < 1e-12) {
        std::vector<Vec2> pts;

        if (segment_circle_intersections(s.a, s.b, a, r, pts)) {
            for (const auto& p : pts) {
                add_param_for_point(params, s, p);
            }
        }

        return params;
    }

    Vec2 d;
    d.x = (b.x - a.x) / len;
    d.y = (b.y - a.y) / len;

    Vec2 n;
    n.x = -d.y;
    n.y = d.x;

    Vec2 a1{a.x + n.x * r, a.y + n.y * r};
    Vec2 b1{b.x + n.x * r, b.y + n.y * r};

    Vec2 a2{a.x - n.x * r, a.y - n.y * r};
    Vec2 b2{b.x - n.x * r, b.y - n.y * r};

    Vec2 p;

    if (segment_intersection(s.a, s.b, a1, b1, p)) {
        add_param_for_point(params, s, p);
    }

    if (segment_intersection(s.a, s.b, a2, b2, p)) {
        add_param_for_point(params, s, p);
    }

    std::vector<Vec2> pts;

    if (segment_circle_intersections(s.a, s.b, a, r, pts)) {
        for (const auto& q : pts) {
            if (dot(sub(q, a), d) <= 1e-7) {
                add_param_for_point(params, s, q);
            }
        }
    }

    pts.clear();

    if (segment_circle_intersections(s.a, s.b, b, r, pts)) {
        for (const auto& q : pts) {
            if (dot(sub(q, b), d) >= -1e-7) {
                add_param_for_point(params, s, q);
            }
        }
    }

    std::sort(params.begin(), params.end());

    std::vector<double> clean;

    for (double t : params) {
        if (clean.empty() || std::fabs(t - clean.back()) > 1e-7) {
            clean.push_back(t);
        }
    }

    return clean;
}

std::vector<Segment> split_segment(const Segment& s, std::vector<double> params) {
    std::vector<double> all;

    all.push_back(0.0);
    all.push_back(1.0);

    for (double t : params) {
        if (t > 1e-7 && t < 1.0 - 1e-7) {
            all.push_back(t);
        }
    }

    std::sort(all.begin(), all.end());

    std::vector<double> clean;

    for (double t : all) {
        if (clean.empty() || std::fabs(t - clean.back()) > 1e-7) {
            clean.push_back(t);
        }
    }

    std::vector<Segment> out;

    for (std::size_t i = 0; i + 1 < clean.size(); ++i) {
        double t0 = clean[i];
        double t1 = clean[i + 1];

        if (t1 - t0 < 1e-7) {
            continue;
        }

        out.push_back({point_at(s, t0), point_at(s, t1)});
    }

    return out;
}

std::vector<Segment> trim_segment_against_capsule(const Segment& s, Vec2 a, Vec2 b, double r, bool keep_outside) {
    std::vector<double> params = intersect_segment_capsule_boundary(s, a, b, r);

    std::vector<Segment> parts = split_segment(s, params);

    std::vector<Segment> out;

    for (const auto& part : parts) {
        Vec2 mid = point_at(part, 0.5);

        bool inside = inside_capsule(mid, a, b, r);

        if (keep_outside) {
            if (!inside) {
                out.push_back(part);
            }
        } else {
            if (inside) {
                out.push_back(part);
            }
        }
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
    Vec2 a{0.0, 0.0};
    Vec2 b{10.0, 0.0};

    double r = 2.0;

    Segment vertical{{5.0, -10.0}, {5.0, 10.0}};

    std::vector<Segment> outside = trim_segment_against_capsule(vertical, a, b, r, true);

    check(outside.size() == 2, "outside count");

    if (outside.size() == 2) {
        check(near_vec(outside[0].b, {5.0, -2.0}), "outside first end");
        check(near_vec(outside[1].a, {5.0, 2.0}), "outside second start");
    }

    std::vector<Segment> inside = trim_segment_against_capsule(vertical, a, b, r, false);

    check(inside.size() == 1, "inside count");

    if (inside.size() == 1) {
        check(near_vec(inside[0].a, {5.0, -2.0}), "inside start");
        check(near_vec(inside[0].b, {5.0, 2.0}), "inside end");
    }

    Segment far{{20.0, -10.0}, {20.0, 10.0}};

    std::vector<Segment> far_outside = trim_segment_against_capsule(far, a, b, r, true);
    std::vector<Segment> far_inside = trim_segment_against_capsule(far, a, b, r, false);

    check(far_outside.size() == 1, "far outside count");
    check(far_inside.empty(), "far inside empty");

    Segment end_line{{10.0, -10.0}, {10.0, 10.0}};

    std::vector<Segment> end_outside = trim_segment_against_capsule(end_line, a, b, r, true);
    std::vector<Segment> end_inside = trim_segment_against_capsule(end_line, a, b, r, false);

    check(end_outside.size() == 2, "end outside count");
    check(end_inside.size() == 1, "end inside count");

    if (failures == 0) {
        printf("ALL TESTS PASS\n");
    } else {
        printf("FAILURES: %d\n", failures);
    }

    return failures;
}
