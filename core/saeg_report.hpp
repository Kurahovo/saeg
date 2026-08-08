#pragma once
#include <array>

#include "saeg_depth_region.hpp"

namespace saeg {

struct Report {
    double removed_area;
    double volume;
    double min_z;
    double bbox_x0;
    double bbox_y0;
    double bbox_x1;
    double bbox_y1;
    bool has_cut;
};

inline Report make_report(const Scene& s, double cell = 0.5) {
    Report r;

    r.removed_area = 0.0;
    r.volume = 0.0;
    r.min_z = s.top_z;
    r.bbox_x0 = 0.0;
    r.bbox_y0 = 0.0;
    r.bbox_x1 = 0.0;
    r.bbox_y1 = 0.0;
    r.has_cut = false;

    for (const auto& cut : s.cuts) {
        if (cut.z < r.min_z) r.min_z = cut.z;
    }
    for (const auto& cut : s.circle_cuts) {
        if (cut.z < r.min_z) r.min_z = cut.z;
    }

    double bb0 = 1e18, bb1 = 1e18, bb2 = -1e18, bb3 = -1e18;

    for (double y = s.stock_y0; y <= s.stock_y1; y += cell) {
        for (double x = s.stock_x0; x <= s.stock_x1; x += cell) {
            Vec2 p{x, y};
            double h = height_at_scene(s, p);

            if (h < s.top_z - 1e-9) {
                r.removed_area += cell * cell;
                r.volume += (s.top_z - h) * cell * cell;

                if (!r.has_cut) {
                    bb0 = x; bb1 = y; bb2 = x; bb3 = y;
                    r.has_cut = true;
                } else {
                    if (x < bb0) bb0 = x;
                    if (y < bb1) bb1 = y;
                    if (x > bb2) bb2 = x;
                    if (y > bb3) bb3 = y;
                }
            }
        }
    }

    if (r.has_cut) {
        r.bbox_x0 = bb0; r.bbox_y0 = bb1;
        r.bbox_x1 = bb2; r.bbox_y1 = bb3;
    }

    return r;
}

} // namespace saeg
