#include <cstdio>
#include <vector>

#include "core/saeg_region.hpp"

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
    std::vector<Capsule> empty_capsules;

    std::vector<std::vector<Curve>> empty_loops =
        build_capsule_union_region(empty_capsules);

    check(empty_loops.empty(), "empty region");

    Capsule horizontal;
    horizontal.a = {-50.0, 0.0};
    horizontal.b = {50.0, 0.0};
    horizontal.r = 5.0;

    Capsule vertical;
    vertical.a = {0.0, -50.0};
    vertical.b = {0.0, 50.0};
    vertical.r = 5.0;

    std::vector<Capsule> crossing;

    crossing.push_back(horizontal);
    crossing.push_back(vertical);

    std::vector<std::vector<Curve>> crossing_loops =
        build_capsule_union_region(crossing);

    check(crossing_loops.size() == 1, "crossing region loops");

    if (!crossing_loops.empty()) {
        check(crossing_loops[0].size() == 12, "crossing region size");
        check(curves_closed(crossing_loops[0]), "crossing region closed");
    }

    Capsule left;
    left.a = {0.0, 0.0};
    left.b = {10.0, 0.0};
    left.r = 2.0;

    Capsule right;
    right.a = {50.0, 0.0};
    right.b = {60.0, 0.0};
    right.r = 2.0;

    std::vector<Capsule> disjoint;

    disjoint.push_back(left);
    disjoint.push_back(right);

    std::vector<std::vector<Curve>> disjoint_loops =
        build_capsule_union_region(disjoint);

    check(disjoint_loops.size() == 2, "disjoint region loops");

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

    std::vector<Capsule> containment;

    containment.push_back(big);
    containment.push_back(small);

    std::vector<std::vector<Curve>> containment_loops =
        build_capsule_union_region(containment);

    check(containment_loops.size() == 1, "containment region loops");

    if (!containment_loops.empty()) {
        check(containment_loops[0].size() == 4, "containment region size");
        check(curves_closed(containment_loops[0]), "containment region closed");
    }

    if (failures == 0) {
        printf("ALL TESTS PASS\n");
    } else {
        printf("FAILURES: %d\n", failures);
    }

    return failures;
}
