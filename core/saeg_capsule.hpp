#pragma once
#include <array>

#include "saeg_intersect.hpp"

namespace saeg {

struct Capsule {
    Vec2 a;
    Vec2 b;
    double r;

    bool is_arc = false;
    bool clockwise = false;
    Vec2 center{0.0, 0.0};
    double R = 0.0;
    double a0 = 0.0;
    double a1 = 0.0;
};

inline Vec2 point_on_segment(Vec2 a, Vec2 b, double t) {
    if (t < 0.0) t = 0.0;
    if (t > 1.0) t = 1.0;

    return {a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t};
}

inline double dist_point_segment(Vec2 p, Vec2 a, Vec2 b) {
    Vec2 ab = sub(b, a);
    Vec2 ap = sub(p, a);

    double len2 = dot(ab, ab);

    double t = 0.0;
    if (len2 > 1e-12) {
        t = dot(ap, ab) / len2;
    }

    if (t < 0.0) t = 0.0;
    if (t > 1.0) t = 1.0;

    Vec2 c = point_on_segment(a, b, t);

    return dist(p, c);
}

inline double sweep_for_arc(double a0, double a1, bool clockwise) {
    double s = a1 - a0;
    while (s < 0.0) s += 2.0 * PI;
    while (s > 2.0 * PI) s -= 2.0 * PI;

    if (clockwise) {
        if (s < 1e-9) s = 2.0 * PI;
        return 2.0 * PI - s;
    }

    if (s < 1e-9) s = 2.0 * PI;
    return s;
}

inline bool inside_capsule(Vec2 p, const Capsule& cap) {
    if (cap.is_arc) {
        double d = dist(p, cap.center);

        if (d > cap.R + cap.r + 1e-7) {
            return false;
        }

        if (cap.R > cap.r && d < cap.R - cap.r - 1e-7) {
            return false;
        }

        double ang = std::atan2(p.y - cap.center.y, p.x - cap.center.x);

        double diff = ang - cap.a0;
        while (diff < 0.0) diff += 2.0 * PI;
        while (diff >= 2.0 * PI) diff -= 2.0 * PI;

        double sweep = sweep_for_arc(cap.a0, cap.a1, cap.clockwise);

        if (cap.clockwise) {
            if (2.0 * PI - diff <= sweep + 1e-9) {
                return true;
            }
        } else {
            if (diff <= sweep + 1e-9) {
                return true;
            }
        }

        Vec2 s0{cap.center.x + cap.R * std::cos(cap.a0),
                cap.center.y + cap.R * std::sin(cap.a0)};
        Vec2 s1{cap.center.x + cap.R * std::cos(cap.a1),
                cap.center.y + cap.R * std::sin(cap.a1)};

        return dist(p, s0) <= cap.r + 1e-7 || dist(p, s1) <= cap.r + 1e-7;
    }

    return dist_point_segment(p, cap.a, cap.b) <= cap.r + 1e-7;
}

inline std::vector<Curve> make_capsule_curves(const Capsule& cap) {
    std::vector<Curve> curves;

    if (cap.is_arc) {
        double sweep = sweep_for_arc(cap.a0, cap.a1, cap.clockwise);

        if (sweep >= 2.0 * PI - 1e-6) {
            curves.push_back(make_arc_angles(cap.center, cap.R + cap.r, cap.a0, cap.a0 + PI));
            curves.push_back(make_arc_angles(cap.center, cap.R + cap.r, cap.a0 + PI, cap.a0 + 2.0 * PI));
            if (cap.R > cap.r) {
                if (cap.clockwise) {
                    curves.push_back(make_arc_angles(cap.center, cap.R - cap.r, cap.a0 + 2.0 * PI, cap.a0 + PI));
                    curves.push_back(make_arc_angles(cap.center, cap.R - cap.r, cap.a0 + PI, cap.a0));
                } else {
                    curves.push_back(make_arc_angles(cap.center, cap.R - cap.r, cap.a0, cap.a0 + PI));
                    curves.push_back(make_arc_angles(cap.center, cap.R - cap.r, cap.a0 + PI, cap.a0 + 2.0 * PI));
                }
            }
            return curves;
        }

        if (cap.clockwise) {
            curves.push_back(make_arc_angles(cap.center, cap.R + cap.r, cap.a0 + 2.0 * PI, cap.a0 + 2.0 * PI - sweep));

            if (cap.R > cap.r) {
                curves.push_back(make_arc_angles(cap.center, cap.R - cap.r, cap.a0 + 2.0 * PI - sweep, cap.a0 + 2.0 * PI));
            }

            Vec2 e0{cap.center.x + cap.R * std::cos(cap.a0),
                    cap.center.y + cap.R * std::sin(cap.a0)};
            Vec2 e1{cap.center.x + cap.R * std::cos(cap.a1),
                    cap.center.y + cap.R * std::sin(cap.a1)};

            curves.push_back(make_arc_angles(e0, cap.r, cap.a0 + PI, cap.a0 + 2.0 * PI));
            curves.push_back(make_arc_angles(e1, cap.r, cap.a1, cap.a1 + PI));
        } else {
            curves.push_back(make_arc_angles(cap.center, cap.R + cap.r, cap.a0, cap.a1));

            if (cap.R > cap.r) {
                curves.push_back(make_arc_angles(cap.center, cap.R - cap.r, cap.a1, cap.a0));
            }

            Vec2 e0{cap.center.x + cap.R * std::cos(cap.a0),
                    cap.center.y + cap.R * std::sin(cap.a0)};
            Vec2 e1{cap.center.x + cap.R * std::cos(cap.a1),
                    cap.center.y + cap.R * std::sin(cap.a1)};

            curves.push_back(make_arc_angles(e0, cap.r, cap.a0 + PI, cap.a0 + 2.0 * PI));
            curves.push_back(make_arc_angles(e1, cap.r, cap.a1, cap.a1 + PI));
        }

        return curves;
    }

    double dx = cap.b.x - cap.a.x;
    double dy = cap.b.y - cap.a.y;

    double len = std::sqrt(dx * dx + dy * dy);

    if (len < 1e-12) {
        curves.push_back(make_arc_angles(cap.a, cap.r, 0.0, PI));
        curves.push_back(make_arc_angles(cap.a, cap.r, PI, 0.0));

        return curves;
    }

    Vec2 n;
    n.x = -dy / len;
    n.y = dx / len;

    Vec2 a1{cap.a.x + n.x * cap.r, cap.a.y + n.y * cap.r};
    Vec2 b1{cap.b.x + n.x * cap.r, cap.b.y + n.y * cap.r};

    Vec2 b2{cap.b.x - n.x * cap.r, cap.b.y - n.y * cap.r};
    Vec2 a2{cap.a.x - n.x * cap.r, cap.a.y - n.y * cap.r};

    curves.push_back(make_line(a2, b2));
    curves.push_back(make_arc_points(cap.b, cap.r, b2, b1));
    curves.push_back(make_line(b1, a1));
    curves.push_back(make_arc_points(cap.a, cap.r, a1, a2));

    return curves;
}

inline std::vector<double> intersect_curve_capsule_boundary(const Curve& c, const Capsule& cap) {
    std::vector<double> params;

    std::vector<Curve> boundary = make_capsule_curves(cap);

    for (const auto& b : boundary) {
        std::vector<double> tmp;

        if (intersect_curve_curve(c, b, tmp)) {
            for (double p : tmp) {
                params.push_back(p);
            }
        }
    }

    std::sort(params.begin(), params.end());

    std::vector<double> clean;

    for (double p : params) {
        if (clean.empty() || std::fabs(p - clean.back()) > 1e-7) {
            clean.push_back(p);
        }
    }

    return clean;
}

} // namespace saeg
