#pragma once
#include <array>

#include <sstream>
#include <cctype>
#include <cstdlib>
#include <cmath>

#include "saeg_program.hpp"

namespace saeg {

struct ToolMove {
    double x, y, z, r, f;
};

inline bool parse_gcode(std::istream& in, Scene& s, double tool_radius,
                        double arc_tol = 0.004,
                        std::vector<ToolMove>* moves = nullptr) {
    std::string line;

    Vec2 cur{0.0, 0.0};
    double z = s.top_z;
    double cur_r = tool_radius;
    double cur_f = 100.0;

    std::vector<Vec2> path;

    auto rec = [&](double x, double y, double zz) {
        if (moves && zz < s.top_z) {
            moves->push_back({x, y, zz, cur_r, cur_f});
        }
    };

    auto flush = [&]() {
        if (path.size() >= 2 && z < s.top_z) {
            apply_depth_path_operation(s, path, cur_r, z);
        }

        path.clear();
    };

    while (std::getline(in, line)) {
        std::istringstream ls(line);
        std::string word;

        int g = -1;
        double x = cur.x;
        double y = cur.y;
        double nz = z;
        double I = 0.0;
        double J = 0.0;
        bool has_xy = false;
        bool has_ij = false;
        bool has_d = false;
        double dval = 0.0;

        while (ls >> word) {
            const char* vp = word.c_str() + 1;
            if (*vp == '=') ++vp;
            double val = std::atof(vp);
            char c = static_cast<char>(std::toupper(static_cast<unsigned char>(word[0])));

            if (c == 'G') {
                g = static_cast<int>(val);
            } else if (c == 'X') {
                x = val; has_xy = true;
            } else if (c == 'Y') {
                y = val; has_xy = true;
            } else if (c == 'Z') {
                nz = val;
            } else if (c == 'I') {
                I = val; has_ij = true;
            } else if (c == 'J') {
                J = val; has_ij = true;
            } else if (c == 'F') { cur_f = val > 0 ? val : cur_f; } else if (c == 'D') {
                dval = val; has_d = true;
            }
        }

        if (has_d) {
            flush();
            cur_r = dval * 0.5;
        }

        if (g == 0) {
            flush();
            cur.x = x; cur.y = y;
        } else if (g == 1) {
            if (nz != z) {
                flush();
                z = nz;
                path.push_back(cur);
                rec(cur.x, cur.y, z);
            }

            if (has_xy) {
                if (path.empty()) path.push_back(cur);
                path.push_back({x, y});
                rec(x, y, z);
            }

            cur.x = x; cur.y = y;
        } else if (g == 2 || g == 3) {
            if (nz != z) {
                flush();
                z = nz;
                path.push_back(cur);
                rec(cur.x, cur.y, z);
            }

            if (has_xy && has_ij) {
                if (path.empty()) path.push_back(cur);

                Vec2 center{cur.x + I, cur.y + J};
                double r = dist(cur, center);

                if (r > 1e-9) {
                    double a0 = std::atan2(cur.y - center.y, cur.x - center.x);
                    double a1 = std::atan2(y - center.y, x - center.x);
                    double two_pi = 2.0 * PI;
                    double da = a1 - a0;

                    if (g == 3) {
                        while (da <= 0.0) da += two_pi;
                        while (da > two_pi) da -= two_pi;
                    } else {
                        while (da >= 0.0) da -= two_pi;
                        while (da < -two_pi) da += two_pi;
                    }

                    double step = 2.0 * std::acos(std::max(-1.0, std::min(1.0, 1.0 - arc_tol / r)));
                    int n = static_cast<int>(std::ceil(std::fabs(da) / step));
                    if (n < 1) n = 1;

                    for (int k = 1; k <= n; ++k) {
                        double ang = a0 + da * static_cast<double>(k) / n;
                        Vec2 pt{center.x + r * std::cos(ang),
                                center.y + r * std::sin(ang)};
                        path.push_back(pt);
                        rec(pt.x, pt.y, z);
                    }
                }
            }

            cur.x = x; cur.y = y;
        }
    }

    flush();

    return true;
}

} // namespace saeg
