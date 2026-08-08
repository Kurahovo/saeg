#pragma once
#include <array>

#include "saeg_trim.hpp"

namespace saeg {

inline std::vector<std::vector<Curve>> assemble_loops(std::vector<Curve> pieces) {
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

inline std::vector<std::vector<Curve>> union_capsules_boundary(
    const Capsule& a,
    const Capsule& b
) {
    if (near_vec(a.a, b.a) &&
        near_vec(a.b, b.b) &&
        near_eq(a.r, b.r)) {
        return {make_capsule_curves(a)};
    }

    std::vector<Curve> pieces;

    std::vector<Curve> boundary_a = make_capsule_curves(a);
    std::vector<Curve> boundary_b = make_capsule_curves(b);

    std::vector<Curve> trimmed_a = trim_curves_against_capsule(boundary_a, b, true);
    std::vector<Curve> trimmed_b = trim_curves_against_capsule(boundary_b, a, true);

    for (const auto& c : trimmed_a) {
        pieces.push_back(c);
    }

    for (const auto& c : trimmed_b) {
        pieces.push_back(c);
    }

    return assemble_loops(pieces);
}

} // namespace saeg
