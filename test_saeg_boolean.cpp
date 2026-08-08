#include <cstdio>
#include <vector>

#include "core/saeg_boolean.hpp"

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

int main() {
    Capsule horizontal;
    horizontal.a = {-50.0, 0.0};
    horizontal.b = {50.0, 0.0};
    horizontal.r = 5.0;

    Capsule vertical;
    vertical.a = {0.0, -50.0};
    vertical.b = {0.0, 50.0};
    vertical.r = 5.0;

    std::vector<std::vector<Curve>> cross_loops =
        union_capsules_boundary(horizontal, vertical);

    check(cross_loops.size() == 1, "crossing loop count");

    if (!cross_loops.empty()) {
        check(cross_loops[0].size() == 12, "crossing loop size");
        check(curves_closed(cross_loops[0]), "crossing loop closed");
    }

    Capsule left;
    left.a = {0.0, 0.0};
    left.b = {10.0, 0.0};
    left.r = 2.0;

    Capsule right;
    right.a = {50.0, 0.0};
    right.b = {60.0, 0.0};
    right.r = 2.0;

    std::vector<std::vector<Curve>> disjoint_loops =
        union_capsules_boundary(left, right);

    check(disjoint_loops.size() == 2, "disjoint loop count");

    if (disjoint_loops.size() == 2) {
        check(disjoint_loops[0].size() == 4, "disjoint loop 0 size");
        check(disjoint_loops[1].size() == 4, "disjoint loop 1 size");
        check(curves_closed(disjoint_loops[0]), "disjoint loop 0 closed");
        check(curves_closed(disjoint_loops[1]), "disjoint loop 1 closed");
    }

    Capsule big;
    big.a = {-20.0, 0.0};
    big.b = {20.0, 0.0};
    big.r = 10.0;

    Capsule small;
    small.a = {-5.0, 0.0};
    small.b = {5.0, 0.0};
    small.r = 3.0;

    std::vector<std::vector<Curve>> containment_loops =
        union_capsules_boundary(big, small);

    check(containment_loops.size() == 1, "containment loop count");

    if (!containment_loops.empty()) {
        check(containment_loops[0].size() == 4, "containment loop size");
        check(curves_closed(containment_loops[0]), "containment loop closed");
    }

    if (failures == 0) {
        printf("ALL TESTS PASS\n");
    } else {
        printf("FAILURES: %d\n", failures);
    }

    return failures;
}
