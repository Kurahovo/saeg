#include <cstdio>
#include <vector>
#include <cmath>

#include "core/saeg_tess.hpp"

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

double tri_sum(const std::vector<Vec2>& p,
               const std::vector<std::array<int, 3>>& t) {
    double s = 0.0;
    for (const auto& tr : t) {
        s += tri_area(p[tr[0]], p[tr[1]], p[tr[2]]);
    }
    return s;
}

int main() {
    std::vector<Vec2> rect = {{0, 0}, {10, 0}, {10, 5}, {0, 5}};
    auto tr = triangulate(rect);
    check(tr.size() == 2, "rect two triangles");
    check(std::fabs(tri_sum(rect, tr) - 50.0) < 1e-6, "rect area");

    std::vector<Vec2> L = {{0, 0}, {10, 0}, {10, 5}, {5, 5}, {5, 10}, {0, 10}};
    auto tl = triangulate(L);
    check(tl.size() == 4, "L four triangles");
    check(std::fabs(tri_sum(L, tl) - 75.0) < 1e-6, "L area");

    std::vector<Curve> circle;
    circle.push_back(make_arc_angles({0, 0}, 5.0, 0.0, PI));
    circle.push_back(make_arc_angles({0, 0}, 5.0, PI, 2.0 * PI));

    std::vector<Vec2> cp = sample_loop(circle, 32);
    auto tc = triangulate(cp);

    double expect = PI * 25.0;
    double got = tri_sum(cp, tc);

    check(std::fabs(got - expect) / expect < 0.02, "circle area");

    if (failures == 0) {
        printf("ALL TESTS PASS\n");
    } else {
        printf("FAILURES: %d\n", failures);
    }

    return failures;
}
