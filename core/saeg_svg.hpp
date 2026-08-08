#pragma once
#include <array>

#include <fstream>
#include <sstream>
#include <string>
#include <vector>
#include <algorithm>

#include "saeg_scene.hpp"

namespace saeg {

inline double svg_x(const Scene& s, Vec2 p) {
    return p.x - s.stock_x0;
}

inline double svg_y(const Scene& s, Vec2 p) {
    return s.stock_y1 - p.y;
}

inline void write_curve_svg(std::ofstream& out, const Scene& s, const Curve& c) {
    if (c.type == CurveType::Line) {
        Vec2 p1 = c.p1;
        Vec2 p2 = c.p2;

        out << "<line "
            << "x1=\"" << svg_x(s, p1) << "\" "
            << "y1=\"" << svg_y(s, p1) << "\" "
            << "x2=\"" << svg_x(s, p2) << "\" "
            << "y2=\"" << svg_y(s, p2) << "\" "
            << "stroke=\"black\" stroke-width=\"0.5\"/>\n";

        return;
    }

    out << "<polyline points=\"";

    int segments = 64;

    for (int i = 0; i <= segments; ++i) {
        double u = static_cast<double>(i) / static_cast<double>(segments);

        Vec2 p = point_at_curve_param(c, u);

        out << svg_x(s, p) << "," << svg_y(s, p);

        if (i < segments) {
            out << " ";
        }
    }

    out << "\" fill=\"none\" stroke=\"black\" stroke-width=\"0.5\"/>\n";
}

inline std::string depth_color(double z) {
    double t = -z;

    if (t < 0.0) t = 0.0;
    if (t > 50.0) t = 50.0;

    double light = 85.0 - t * 2.5; if (light < 25.0) light = 25.0;

    return "hsl(210,40%," + std::to_string(light) + "%)";
}

inline bool write_scene_svg(const Scene& s, const char* filename) {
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

    for (const auto& e : s.edges) {
        write_curve_svg(out, s, e.curve);
    }

    out << "</svg>\n";

    return out.good();
}

inline bool write_scene_svg_shaded(const Scene& s, const char* filename) {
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

    struct Fill {
        double z;
        std::string body;
    };

    std::vector<Fill> fills;

    for (const auto& cut : s.cuts) {
        std::ostringstream os;

        os << "<line "
           << "x1=\"" << svg_x(s, cut.cap.a) << "\" "
           << "y1=\"" << svg_y(s, cut.cap.a) << "\" "
           << "x2=\"" << svg_x(s, cut.cap.b) << "\" "
           << "y2=\"" << svg_y(s, cut.cap.b) << "\" "
           << "stroke=\"" << depth_color(cut.z) << "\" "
           << "stroke-width=\"" << 2.0 * cut.cap.r << "\" "
           << "stroke-linecap=\"round\"/>\n";

        fills.push_back({cut.z, os.str()});
    }

    for (const auto& cc : s.circle_cuts) {
        std::ostringstream os;

        os << "<circle "
           << "cx=\"" << svg_x(s, cc.circle.center) << "\" "
           << "cy=\"" << svg_y(s, cc.circle.center) << "\" "
           << "r=\"" << cc.circle.r << "\" "
           << "fill=\"" << depth_color(cc.z) << "\"/>\n";

        fills.push_back({cc.z, os.str()});
    }

    std::sort(fills.begin(), fills.end(),
              [](const Fill& a, const Fill& b) {
                  return a.z > b.z;
              });

    for (const auto& f : fills) {
        out << f.body;
    }

    for (const auto& e : s.edges) {
        write_curve_svg(out, s, e.curve);
    }

    out << "</svg>\n";

    return out.good();
}

} // namespace saeg
