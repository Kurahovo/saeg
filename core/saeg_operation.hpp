#pragma once
#include <array>

#include "saeg_path.hpp"

namespace saeg {

inline bool apply_path_operation(
    Scene& s,
    const std::vector<Vec2>& path,
    double radius,
    double z
) {
    if (path.size() < 2) {
        return false;
    }

    std::vector<Capsule> caps = polyline_to_capsules_extended(
        path,
        radius,
        radius * 0.2
    );

    return add_capsule_region_patch(s, caps, z);
}

} // namespace saeg
