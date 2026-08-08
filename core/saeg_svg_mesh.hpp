#pragma once
#include <array>

#include "saeg_svg_filled.hpp"
#include "saeg_tess.hpp"

namespace saeg {

inline bool write_scene_svg_mesh(const Scene& s, const char* filename) {
    std::ofstream out(filename);

    if (!out) {
        return false;
    }

    out.precision(6);

    double w = s.stock_x1 - s.stock_x0;
    double h = s.stock_y1 - s.stock_y0;

    out << "<svg xmlns=\"http://www.w3.org/2000/svg\" "
        << "width=\"" << w << "\" "
        << "height=\"" << h << "\" "
        << "viewBox=\"0 0 " << w << " " << h << "\">\n";

    out << "<rect x=\"0\" y=\"0\" width=\"" << w << "\" height=\"" << h << "\" "
        << "fill=\"#eeeeee\" stroke=\"#999999\" stroke-width=\"1\"/>\n";

    std::vector<const Region*> rs;

    for (const auto& r : s.regions) {
        rs.push_back(&r);
    }

    std::sort(rs.begin(), rs.end(),
              [](const Region* a, const Region* b) {
                  return a->z > b->z;
              });

    for (const Region* r : rs) {
        std::vector<std::vector<Curve>> loops =
            build_capsule_union_region(r->capsules);

        std::string color = depth_color(r->z);

        for (const auto& loop : loops) {
            std::vector<Vec2> pts = sample_loop(loop, 16);

            if (polygon_area(pts) < 0.0) {
                continue;
            }

            std::vector<std::array<int, 3>> tris = triangulate(pts);

            for (const auto& t : tris) {
                out << "<path d=\"M"
                    << svg_x(s, pts[t[0]]) << " " << svg_y(s, pts[t[0]])
                    << " L" << svg_x(s, pts[t[1]]) << " " << svg_y(s, pts[t[1]])
                    << " L" << svg_x(s, pts[t[2]]) << " " << svg_y(s, pts[t[2]])
                    << " Z\" fill=\"" << color << "\" "
                    << "stroke=\"#00000055\" stroke-width=\"0.3\"/>\n";
            }
        }
    }

    for (const auto& e : s.edges) {
        write_curve_svg(out, s, e.curve);
    }

    out << "</svg>\n";

    return out.good();
}

} // namespace saeg
