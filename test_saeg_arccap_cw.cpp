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
    Capsule ccw;
    ccw.is_arc = true;
    ccw.clockwise = false;
    ccw.center = {0.0, 0.0};
    ccw.R = 20.0;
    ccw.a0 = 0.0;
    ccw.a1 = PI;
    ccw.r = 5.0;

    Capsule cw;
    cw.is_arc = true;
    cw.clockwise = true;
    cw.center = {0.0, 0.0};
    cw.R = 20.0;
    cw.a0 = 0.0;
    cw.a1 = PI;
    cw.r = 5.0;

    check(inside_capsule({0.0, 20.0}, ccw), "ccw mid top");
    check(!inside_capsule({0.0, -20.0}, ccw), "ccw not bottom");

    check(inside_capsule({0.0, -20.0}, cw), "cw mid bottom");
    check(!inside_capsule({0.0, 20.0}, cw), "cw not top");

    std::vector<Capsule> c1; c1.push_back(cw);
    std::vector<std::vector<Curve>> loops_cw = build_capsule_union_region(c1);

    check(loops_cw.size() == 1, "cw one loop");
    if (!loops_cw.empty()) {
        check(curves_closed(loops_cw[0]), "cw loop closed");
    }

    Capsule full_ccw;
    full_ccw.is_arc = true;
    full_ccw.clockwise = false;
    full_ccw.center = {0.0, 0.0};
    full_ccw.R = 20.0;
    full_ccw.a0 = 0.0;
    full_ccw.a1 = 0.0;
    full_ccw.r = 5.0;

    std::vector<Capsule> c2; c2.push_back(full_ccw);
    std::vector<std::vector<Curve>> full = build_capsule_union_region(c2);

    check(full.size() == 2, "full circle two loops");
    if (!full.empty()) {
        check(full[0].size() == 2 && full[1].size() == 2, "full circle arcs");
    }

    if (failures == 0) {
        printf("ALL TESTS PASS\n");
    } else {
        printf("FAILURES: %d\n", failures);
    }

    return failures;
}
