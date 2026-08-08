#pragma once
#include <array>

#include "saeg_svg.hpp"
#include "saeg_depth_region.hpp"

namespace saeg {

inline void write_loop_path(
    std::ofstream& out,
    const Scene& s,
    const std::vector<Curve>& loop
) {
    bool first = true;

    for (const auto& curve : loop) {
        int seg = (curve.type == CurveType::Line) ? 1 : 24;

        for (int i = 0; i <= seg; ++i) {
            double u = static_cast<double>(i) / static_cast<double>(seg);
            Vec2 p = point_at_curve_param(curve, u);

            out << (first ? "M" : "L")
                << svg_x(s, p) << " " << svg_y(s, p) << " ";

            first = false;
        }
    }

    out << "Z ";
}

inline bool write_scene_svg_filled(const Scene& s, const char* filename) {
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

        out << "<path fill=\"" << depth_color(r->z) << "\" "
            << "fill-rule=\"evenodd\" stroke=\"none\" d=\"";

        for (const auto& loop : loops) {
            write_loop_path(out, s, loop);
        }

        out << "\"/>\n";
    }

    for (const auto& e : s.edges) {
        write_curve_svg(out, s, e.curve);
    }

    out << "</svg>\n";

    return out.good();
}

} // namespace saeg
