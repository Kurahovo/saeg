#include <cstdio>
#include <cmath>
#include <vector>

struct Vec2 {
    double x;
    double y;
};

struct Segment {
    Vec2 a;
    Vec2 b;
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

double dot(Vec2 a, Vec2 b) {
    return a.x * b.x + a.y * b.y;
}

double cross(Vec2 a, Vec2 b) {
    return a.x * b.y - a.y * b.x;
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

Vec2 point_at_segment(const Segment& s, double t) {
    if (t < 0.0) t = 0.0;
    if (t > 1.0) t = 1.0;

    return {s.a.x + (s.b.x - s.a.x) * t,
            s.a.y + (s.b.y - s.a.y) * t};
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

Curve make_arc_angles(Vec2 center, double radius, double a0, double a1) {
    Curve c;

    c.type = CURVE_ARC;

    c.center = center;
    c.radius = radius;

    c.a0 = norm_angle(a0);
    c.a1 = norm_angle(a1);

    c.p1 = point_at_angle(center, radius, c.a0);
    c.p2 = point_at_angle(center, radius, c.a1);

    return c;
}

Curve make_arc_points(Vec2 center, double radius, Vec2 start, Vec2 end) {
    double a0 = std::atan2(start.y - center.y, start.x - center.x);
    double a1 = std::atan2(end.y - center.y, end.x - center.x);

    return make_arc_angles(center, radius, a0, a1);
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

Vec2 curve_mid(const Curve& c) {
    if (c.type == CURVE_LINE) {
        return {(c.p1.x + c.p2.x) * 0.5,
                (c.p1.y + c.p2.y) * 0.5};
    }

    double sw = sweep_ccw(c.a0, c.a1);

    double angle = norm_angle(c.a0 + sw * 0.5);

    return point_at_angle(c.center, c.radius, angle);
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

    Vec2 c = point_at_segment({a, b}, t);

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

    Vec2 closest = point_at_segment({a, b}, t);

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

        out.push_back(point_at_segment({a, b}, tt));
    };

    if (std::fabs(t1 - t2) <= 1e-7) {
        add_point(t1);
    } else {
        add_point(t1);
        add_point(t2);
    }

    return !out.empty();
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

        out.push_back({point_at_segment(s, t0), point_at_segment(s, t1)});
    }

    return out;
}

std::vector<Segment> trim_segment_against_capsule(const Segment& s, Vec2 a, Vec2 b, double r, bool keep_outside) {
    std::vector<double> params = intersect_segment_capsule_boundary(s, a, b, r);

    std::vector<Segment> parts = split_segment(s, params);

    std::vector<Segment> out;

    for (const auto& part : parts) {
        Vec2 mid = point_at_segment(part, 0.5);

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

std::vector<Curve> make_capsule_curves(Vec2 a, Vec2 b, double r) {
    std::vector<Curve> curves;

    double dx = b.x - a.x;
    double dy = b.y - a.y;

    double len = std::sqrt(dx * dx + dy * dy);

    if (len < 1e-12) {
        curves.push_back(make_arc_angles(a, r, 0.0, PI));
        curves.push_back(make_arc_angles(a, r, PI, 0.0));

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
    curves.push_back(make_arc_points(b, r, b2, b1));
    curves.push_back(make_line(b1, a1));
    curves.push_back(make_arc_points(a, r, a1, a2));

    return curves;
}

std::vector<Curve> trim_curve_against_capsule_simple(const Curve& c, Vec2 a, Vec2 b, double r, bool keep_outside) {
    std::vector<Curve> out;

    if (c.type == CURVE_LINE) {
        Segment s{c.p1, c.p2};

        std::vector<Segment> parts = trim_segment_against_capsule(s, a, b, r, keep_outside);

        for (const auto& part : parts) {
            out.push_back(make_line(part.a, part.b));
        }

        return out;
    }

    Vec2 mid = curve_mid(c);

    bool inside = inside_capsule(mid, a, b, r);

    if (keep_outside) {
        if (!inside) {
            out.push_back(c);
        }
    } else {
        if (inside) {
            out.push_back(c);
        }
    }

    return out;
}

bool is_loop_closed(const std::vector<Curve>& loop) {
    if (loop.empty()) {
        return false;
    }

    return near_vec(curve_end(loop.back()), curve_start(loop.front()));
}

std::vector<std::vector<Curve>> assemble_loops(std::vector<Curve> pieces) {
    std::vector<std::vector<Curve>> loops;

    while (!pieces.empty()) {
        std::vector<Curve> loop;

        loop.push_back(pieces.back());
        pieces.pop_back();

        bool changed = true;

        while (changed) {
            changed = false;

            Vec2 target = curve_end(loop.back());

            for (std::size_t i = 0; i < pieces.size(); ++i) {
                if (near_vec(curve_start(pieces[i]), target)) {
                    loop.push_back(pieces[i]);
                    pieces.erase(pieces.begin() + i);
                    changed = true;
                    break;
                }
            }
        }

        loops.push_back(loop);
    }

    return loops;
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
    Vec2 a1{-50.0, 0.0};
    Vec2 b1{50.0, 0.0};

    Vec2 a2{0.0, -50.0};
    Vec2 b2{0.0, 50.0};

    double r = 5.0;

    std::vector<Curve> boundary1 = make_capsule_curves(a1, b1, r);
    std::vector<Curve> boundary2 = make_capsule_curves(a2, b2, r);

    std::vector<Curve> pieces;

    for (const auto& c : boundary1) {
        std::vector<Curve> trimmed = trim_curve_against_capsule_simple(c, a2, b2, r, true);

        for (const auto& t : trimmed) {
            pieces.push_back(t);
        }
    }

    for (const auto& c : boundary2) {
        std::vector<Curve> trimmed = trim_curve_against_capsule_simple(c, a1, b1, r, true);

        for (const auto& t : trimmed) {
            pieces.push_back(t);
        }
    }

    check(pieces.size() == 12, "pieces count");

    std::vector<std::vector<Curve>> loops = assemble_loops(pieces);

    check(loops.size() == 1, "loop count");

    if (!loops.empty()) {
        check(loops[0].size() == 12, "loop size");
        check(is_loop_closed(loops[0]), "loop closed");
    }

    if (failures == 0) {
        printf("ALL TESTS PASS\n");
    } else {
        printf("FAILURES: %d\n", failures);
    }

    return failures;
}
