#include <cstdio>
#include "core/saeg_curve.hpp"

using namespace saeg;

int failures = 0;

void check(bool ok, const char* name) {
    if (ok) {
        printf("PASS: %s\n", name);
    } else {
        printf("FAIL: %s\n", name);
        ++failures;
    }
}

bool chain_connected(const std::vector<Curve>& curves) {
    if (curves.empty()) {
        return false;
    }

    for (std::size_t i = 0; i + 1 < curves.size(); ++i) {
        if (!near_vec(curve_end(curves[i]), curve_start(curves[i + 1]))) {
            return false;
        }
    }

    return true;
}

int main() {
    Curve line = make_line({0.0, 0.0}, {10.0, 0.0});

    double u = 0.0;

    bool line_param_ok = curve_param_at(line, {3.0, 0.0}, u);

    check(line_param_ok, "line param exists");
    check(near_eq(u, 0.3), "line param value");

    std::vector<Curve> line_parts = split_curve(line, {0.3, 0.7});

    check(line_parts.size() == 3, "line split count");
    check(chain_connected(line_parts), "line split connected");

    double line_sum = 0.0;

    for (const auto& part : line_parts) {
        line_sum += curve_measure(part);
    }

    check(near_eq(line_sum, 10.0), "line split length");

    Curve arc = make_arc_angles({0.0, 0.0}, 1.0, 0.0, PI);

    bool arc_param_ok = curve_param_at(arc, {0.0, 1.0}, u);

    check(arc_param_ok, "arc param exists");
    check(near_eq(u, 0.5), "arc param value");

    std::vector<Curve> arc_parts = split_curve(arc, {0.5});

    check(arc_parts.size() == 2, "arc split count");
    check(chain_connected(arc_parts), "arc split connected");

    double arc_sum = 0.0;

    for (const auto& part : arc_parts) {
        arc_sum += curve_measure(part);
    }

    check(near_eq(arc_sum, PI), "arc split sweep");

    Curve top = make_arc_angles({0.0, 0.0}, 1.0, 0.0, PI);
    Curve bottom = make_arc_angles({0.0, 0.0}, 1.0, PI, 0.0);

    std::vector<Curve> full_circle;

    full_circle.push_back(top);
    full_circle.push_back(bottom);

    check(curves_closed(full_circle), "full circle closed");

    Curve wrapped = make_arc_angles({0.0, 0.0}, 1.0, 3.0 * PI / 2.0, PI / 2.0);

    std::vector<Curve> wrapped_parts = split_curve(wrapped, {0.5});

    check(wrapped_parts.size() == 2, "wrapped split count");
    check(chain_connected(wrapped_parts), "wrapped split connected");
    check(near_vec(curve_end(wrapped_parts[0]), {1.0, 0.0}), "wrapped split midpoint");

    if (failures == 0) {
        printf("ALL TESTS PASS\n");
    } else {
        printf("FAILURES: %d\n", failures);
    }

    return failures;
}
