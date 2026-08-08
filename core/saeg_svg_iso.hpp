#pragma once
#include <array>

#include "saeg_svg_filled.hpp"

namespace saeg {

inline Vec2 iso_project(double x, double y, double z) {
    double X = (x - y) * 0.866;
    double Y = (x + y) * 0.5 - z;
    return {X, Y};
}

inline bool write_scene_svg_iso(const Scene& s, const char* filename) {
    double minz = s.top_z;
    for (const auto& c : s.cuts) if (c.z < minz) minz = c.z;
    for (const auto& c : s.circle_cuts) if (c.z < minz) minz = c.z;

    double mnX = 1e18, mnY = 1e18, mX = -1e18, mY = -1e18;

    for (double z : {s.top_z, minz}) {
        for (double x : {s.stock_x0, s.stock_x1}) {
            for (double y : {s.stock_y0, s.stock_y1}) {
                Vec2 p = iso_project(x, y, z);
                mnX = std::min(mnX, p.x); mnY = std::min(mnY, p.y);
                mX = std::max(mX, p.x); mY = std::max(mY, p.y);
            }
        }
    }

    double W = mX - mnX + 20;
    double H = mY - mnY + 20;

    std::ofstream out(filename);
    if (!out) return false;
    out.precision(6);

    out << "<svg xmlns=\"http://www.w3.org/2000/svg\" "
        << "width=\"" << W << "\" height=\"" << H << "\" "
        << "viewBox=\"0 0 " << W << " " << H << "\">\n";

    auto P = [&](double x, double y, double z) {
        Vec2 p = iso_project(x, y, z);
        return std::to_string(p.x - mnX + 10) + " " +
               std::to_string(H - (p.y - mnY) - 10);
    };

    Vec2 c00{s.stock_x0, s.stock_y0};
    Vec2 c10{s.stock_x1, s.stock_y0};
    Vec2 c11{s.stock_x1, s.stock_y1};
    Vec2 c01{s.stock_x0, s.stock_y1};

    auto wall = [&](Vec2 a, Vec2 b) {
        out << "<path d=\"M" << P(a.x, a.y, s.top_z)
            << " L" << P(b.x, b.y, s.top_z)
            << " L" << P(b.x, b.y, minz)
            << " L" << P(a.x, a.y, minz)
            << " Z\" fill=\"#b9c4d0\" stroke=\"none\"/>\n";
    };

    wall(c00, c10);
    wall(c10, c11);
    wall(c11, c01);
    wall(c01, c00);

    std::vector<const Region*> rs;
    for (const auto& r : s.regions) rs.push_back(&r);
    std::sort(rs.begin(), rs.end(),
              [](const Region* a, const Region* b) { return a->z < b->z; });

    for (const Region* r : rs) {
        std::vector<std::vector<Curve>> loops =
            build_capsule_union_region(r->capsules);

        for (const auto& loop : loops) {
            std::vector<Vec2> pts = sample_loop(loop, 12);

            for (std::size_t i = 0; i < pts.size(); ++i) {
                std::size_t j = (i + 1) % pts.size();

                out << "<path d=\"M" << P(pts[i].x, pts[i].y, r->z)
                    << " L" << P(pts[j].x, pts[j].y, r->z)
                    << " L" << P(pts[j].x, pts[j].y, s.top_z)
                    << " L" << P(pts[i].x, pts[i].y, s.top_z)
                    << " Z\" fill=\"#8899aa\" stroke=\"none\"/>\n";
            }
        }

        for (const auto& loop : loops) {
            std::vector<Vec2> pts = sample_loop(loop, 12);

            out << "<path fill=\"" << depth_color(r->z) << "\" "
                << "fill-rule=\"evenodd\" stroke=\"none\" d=\"";

            bool first = true;
            for (const auto& p : pts) {
                out << (first ? "M" : "L") << P(p.x, p.y, r->z) << " ";
                first = false;
            }
            out << "Z\"/>\n";
        }
    }

    out << "<path fill=\"#dfe3e8\" fill-rule=\"evenodd\" stroke=\"none\" d=\"";
    out << "M" << P(c00.x, c00.y, s.top_z) << " L" << P(c10.x, c10.y, s.top_z)
        << " L" << P(c11.x, c11.y, s.top_z) << " L" << P(c01.x, c01.y, s.top_z) << " Z ";

    for (const Region* r : rs) {
        std::vector<std::vector<Curve>> loops =
            build_capsule_union_region(r->capsules);
        for (const auto& loop : loops) {
            std::vector<Vec2> pts = sample_loop(loop, 12);
            bool first = true;
            for (const auto& p : pts) {
                out << (first ? "M" : "L") << P(p.x, p.y, s.top_z) << " ";
                first = false;
            }
            out << "Z ";
        }
    }
    out << "\"/>\n";

    out << "</svg>\n";
    return out.good();
}

} // namespace saeg
