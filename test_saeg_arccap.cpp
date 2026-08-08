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
    Capsule cap;
    cap.is_arc = true;
    cap.center = {0.0, 0.0};
    cap.R = 20.0;
    cap.a0 = 0.0;
    cap.a1 = PI;
    cap.r = 5.0;

    check(inside_capsule({0.0, 20.0}, cap), "mid sweep");
    check(inside_capsule({0.0, 24.0}, cap), "outer edge");
    check(!inside_capsule({0.0, 26.0}, cap), "outside outer");
    check(!inside_capsule({0.0, 0.0}, cap), "center empty");
    check(inside_capsule({20.0, 0.0}, cap), "start cap");

    std::vector<Capsule> caps;
    caps.push_back(cap);

    std::vector<std::vector<Curve>> loops = build_capsule_union_region(caps);

    check(loops.size() == 1, "one loop");

    if (!loops.empty()) {
        check(curves_closed(loops[0]), "loop closed");
        check(loops[0].size() == 4, "four arcs");
    }

    if (failures == 0) {
        printf("ALL TESTS PASS\n");
    } else {
        printf("FAILURES: %d\n", failures);
    }

    return failures;
}
