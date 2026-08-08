#pragma once
#include <array>

#include "saeg_depth_region.hpp"

namespace saeg {

struct Grid {
    double x0;
    double y0;
    double cell;

    int nx;
    int ny;

    std::vector<std::vector<int>> cells;
};

inline bool grid_is_circle(int id) {
    return id < 0;
}

inline int grid_decode(int id) {
    return id >= 0 ? id : -1 - id;
}

inline Grid build_grid(const Scene& s, double cell) {
    Grid g;

    g.x0 = s.stock_x0;
    g.y0 = s.stock_y0;
    g.cell = cell;

    double w = s.stock_x1 - s.stock_x0;
    double h = s.stock_y1 - s.stock_y0;

    g.nx = static_cast<int>(std::ceil(w / cell));
    g.ny = static_cast<int>(std::ceil(h / cell));

    if (g.nx < 1) g.nx = 1;
    if (g.ny < 1) g.ny = 1;

    g.cells.assign(static_cast<size_t>(g.nx) * g.ny, {});

    auto add = [&](double bx0, double by0, double bx1, double by1, int id) {
        int i0 = static_cast<int>(std::floor((bx0 - g.x0) / cell));
        int i1 = static_cast<int>(std::floor((bx1 - g.x0) / cell));
        int j0 = static_cast<int>(std::floor((by0 - g.y0) / cell));
        int j1 = static_cast<int>(std::floor((by1 - g.y0) / cell));

        if (i0 < 0) i0 = 0;
        if (j0 < 0) j0 = 0;
        if (i1 >= g.nx) i1 = g.nx - 1;
        if (j1 >= g.ny) j1 = g.ny - 1;

        for (int j = j0; j <= j1; ++j) {
            for (int i = i0; i <= i1; ++i) {
                g.cells[static_cast<size_t>(j) * g.nx + i].push_back(id);
            }
        }
    };

    for (size_t i = 0; i < s.cuts.size(); ++i) {
        const Capsule& c = s.cuts[i].cap;

        double bx0 = std::min(c.a.x, c.b.x) - c.r;
        double bx1 = std::max(c.a.x, c.b.x) + c.r;
        double by0 = std::min(c.a.y, c.b.y) - c.r;
        double by1 = std::max(c.a.y, c.b.y) + c.r;

        add(bx0, by0, bx1, by1, static_cast<int>(i));
    }

    for (size_t j = 0; j < s.circle_cuts.size(); ++j) {
        const Circle& c = s.circle_cuts[j].circle;

        add(c.center.x - c.r, c.center.y - c.r,
            c.center.x + c.r, c.center.y + c.r,
            -1 - static_cast<int>(j));
    }

    return g;
}

inline double height_at_grid(const Scene& s, const Grid& g, Vec2 p) {
    if (!inside_stock(s, p)) {
        return 9999.0;
    }

    int ci = static_cast<int>(std::floor((p.x - g.x0) / g.cell));
    int cj = static_cast<int>(std::floor((p.y - g.y0) / g.cell));

    if (ci < 0) ci = 0;
    if (cj < 0) cj = 0;
    if (ci >= g.nx) ci = g.nx - 1;
    if (cj >= g.ny) cj = g.ny - 1;

    double h = s.top_z;

    const auto& bucket = g.cells[static_cast<size_t>(cj) * g.nx + ci];

    for (int id : bucket) {
        if (grid_is_circle(id)) {
            const CircleCut& cut = s.circle_cuts[grid_decode(id)];

            if (inside_circle(p, cut.circle)) {
                if (cut.z < h) h = cut.z;
            }
        } else {
            const CapsuleCut& cut = s.cuts[id];

            if (inside_capsule(p, cut.cap)) {
                if (cut.z < h) h = cut.z;
            }
        }
    }

    return h;
}

} // namespace saeg
