#pragma once
#include <array>

#include "saeg_grid.hpp"

namespace saeg {

enum class OpType {
    Path,
    Hole
};

struct Operation {
    OpType type;

    std::vector<Vec2> path;
    double radius;

    Circle circle;

    double z;
};

inline Operation make_path_op(
    const std::vector<Vec2>& pts,
    double radius,
    double z
) {
    Operation op;

    op.type = OpType::Path;
    op.path = pts;
    op.radius = radius;
    op.circle = {{0.0, 0.0}, 0.0};
    op.z = z;

    return op;
}

inline Operation make_hole_op(const Circle& circle, double z) {
    Operation op;

    op.type = OpType::Hole;
    op.circle = circle;
    op.radius = 0.0;
    op.z = z;

    return op;
}

inline bool apply_operation(Scene& s, const Operation& op) {
    if (op.type == OpType::Path) {
        return apply_depth_path_operation(s, op.path, op.radius, op.z);
    }

    return apply_hole_operation(s, op.circle, op.z);
}

inline bool run_program(Scene& s, const std::vector<Operation>& program) {
    for (const auto& op : program) {
        if (!apply_operation(s, op)) {
            return false;
        }
    }

    return true;
}

} // namespace saeg
