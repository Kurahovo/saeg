#include <cstdio>
#include <vector>

#include "core/saeg_depth_region.hpp"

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
    std::vector<Vec2> dup;
    dup.push_back({0.0, 0.0});
    dup.push_back({0.0, 0.0});
    dup.push_back({10.0, 0.0});

    std::vector<Vec2> dup_s = simplify_polyline(dup);

    check(dup_s.size() == 2, "duplicate point removed");

    Capsule big;
    big.a = {-20.0, 0.0};
    big.b = {20.0, 0.0};
    big.r = 10.0;

    Capsule small;
    small.a = {-5.0, 0.0};
    small.b = {5.0, 0.0};
    small.r = 3.0;

    std::vector<Capsule> cont;
    cont.push_back(big);
    cont.push_back(small);

    std::vector<std::vector<Curve>> cont_loops = build_capsule_union_region(cont);

    check(cont_loops.size() == 1, "containment one loop");

    if (!cont_loops.empty()) {
        check(curves_closed(cont_loops[0]), "containment closed");
    }

    Scene st = create_stock_scene(-40.0, -40.0, 40.0, 40.0);

    std::vector<Vec2> tan_path;
    tan_path.push_back({-10.0, 0.0});
    tan_path.push_back({10.0, 0.0});

    bool t1 = apply_depth_path_operation(st, tan_path, 5.0, -6.0);

    Circle tan_circle;
    tan_circle.center = {0.0, 10.0};
    tan_circle.r = 5.0;

    bool t2 = apply_hole_operation(st, tan_circle, -6.0);

    check(t1 && t2, "tangent applied");
    check(st.regions.size() == 1, "tangent one region");
    check(near_eq(height_at_scene(st, {0.0, 5.0}), -6.0), "tangent point height");
    check(near_eq(height_at_scene(st, {0.0, 10.0}), -6.0), "circle center height");

    Scene sc = create_stock_scene(-40.0, -40.0, 60.0, 40.0);

    std::vector<Vec2> c1;
    c1.push_back({0.0, 0.0});
    c1.push_back({20.0, 0.0});

    std::vector<Vec2> c2;
    c2.push_back({10.0, 0.0});
    c2.push_back({30.0, 0.0});

    bool o1 = apply_depth_path_operation(sc, c1, 5.0, -8.0);
    bool o2 = apply_depth_path_operation(sc, c2, 5.0, -8.0);

    check(o1 && o2, "collinear applied");
    check(sc.regions.size() == 1, "collinear one region");
    check(near_eq(height_at_scene(sc, {5.0, 0.0}), -8.0), "collinear left");
    check(near_eq(height_at_scene(sc, {25.0, 0.0}), -8.0), "collinear right");

    if (failures == 0) {
        printf("ALL TESTS PASS\n");
    } else {
        printf("FAILURES: %d\n", failures);
    }

    return failures;
}
