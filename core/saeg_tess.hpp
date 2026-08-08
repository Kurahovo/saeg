#pragma once
#include <array>

#include "saeg_region.hpp"

namespace saeg {

inline std::vector<Vec2> sample_loop(const std::vector<Curve>& loop, int arc_seg = 24) {
    std::vector<Vec2> pts;

    for (const auto& curve : loop) {
        int seg = (curve.type == CurveType::Line) ? 1 : arc_seg;

        for (int i = 0; i <= seg; ++i) {
            Vec2 p = point_at_curve_param(curve,
                static_cast<double>(i) / static_cast<double>(seg));

            if (!pts.empty() && near_vec(pts.back(), p)) {
                continue;
            }

            pts.push_back(p);
        }
    }

    while (pts.size() > 1 && near_vec(pts.back(), pts.front())) {
        pts.pop_back();
    }

    return pts;
}

inline double polygon_area(const std::vector<Vec2>& p) {
    double s = 0.0;

    for (std::size_t i = 0; i < p.size(); ++i) {
        std::size_t j = (i + 1) % p.size();
        s += p[i].x * p[j].y - p[j].x * p[i].y;
    }

    return 0.5 * s;
}

inline double tri_area(Vec2 a, Vec2 b, Vec2 c) {
    return 0.5 * std::fabs((b.x - a.x) * (c.y - a.y) -
                           (c.x - a.x) * (b.y - a.y));
}

inline bool point_in_tri(Vec2 p, Vec2 a, Vec2 b, Vec2 c) {
    double d1 = (b.x - a.x) * (p.y - a.y) - (b.y - a.y) * (p.x - a.x);
    double d2 = (c.x - b.x) * (p.y - b.y) - (c.y - b.y) * (p.x - b.x);
    double d3 = (a.x - c.x) * (p.y - c.y) - (a.y - c.y) * (p.x - c.x);

    bool has_neg = (d1 < -1e-9) || (d2 < -1e-9) || (d3 < -1e-9);
    bool has_pos = (d1 > 1e-9) || (d2 > 1e-9) || (d3 > 1e-9);

    return !(has_neg && has_pos);
}

inline std::vector<std::array<int, 3>> triangulate(std::vector<Vec2> poly) {
    std::vector<std::array<int, 3>> out;

    if (poly.size() < 3) {
        return out;
    }

    if (polygon_area(poly) < 0.0) {
        std::reverse(poly.begin(), poly.end());
    }

    std::vector<int> idx;
    for (std::size_t i = 0; i < poly.size(); ++i) {
        idx.push_back(static_cast<int>(i));
    }

    int guard = 0;

    while (idx.size() > 3 && guard++ < 100000) {
        bool found = false;

        for (std::size_t i = 0; i < idx.size(); ++i) {
            std::size_t pi = (i + idx.size() - 1) % idx.size();
            std::size_t ni = (i + 1) % idx.size();

            Vec2 a = poly[idx[pi]];
            Vec2 b = poly[idx[i]];
            Vec2 c = poly[idx[ni]];

            double cr = (b.x - a.x) * (c.y - b.y) - (b.y - a.y) * (c.x - b.x);

            if (cr < 1e-9) {
                continue;
            }

            bool ear = true;

            for (int v : idx) {
                Vec2 p = poly[v];

                if (near_vec(p, a) || near_vec(p, b) || near_vec(p, c)) {
                    continue;
                }

                if (point_in_tri(p, a, b, c)) {
                    ear = false;
                    break;
                }
            }

            if (ear) {
                out.push_back({idx[pi], idx[i], idx[ni]});
                idx.erase(idx.begin() + i);
                found = true;
                break;
            }
        }

        if (!found) {
            break;
        }
    }

    if (idx.size() == 3) {
        out.push_back({idx[0], idx[1], idx[2]});
    }

    return out;
}

} // namespace saeg
