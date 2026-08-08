#include <cstdio>
#include "core/saeg_region.hpp"

using namespace saeg;

int main() {
    Capsule cap;
    cap.is_arc = true;
    cap.center = {0.0, 0.0};
    cap.R = 20.0;
    cap.a0 = 0.0;
    cap.a1 = PI;
    cap.r = 5.0;

    auto curves = make_capsule_curves(cap);

    printf("curves=%d\n", (int)curves.size());

    for (int i = 0; i < (int)curves.size(); ++i) {
        const Curve& c = curves[i];

        if (c.type == CurveType::Line) {
            printf("[%d] LINE  (%.2f,%.2f) -> (%.2f,%.2f)\n",
                   i, c.p1.x, c.p1.y, c.p2.x, c.p2.y);
        } else {
            Vec2 s = point_at_curve_param(c, 0.0);
            Vec2 e = point_at_curve_param(c, 1.0);
            printf("[%d] ARC   (%.2f,%.2f) -> (%.2f,%.2f)\n",
                   i, s.x, s.y, e.x, e.y);
        }
    }

    return 0;
}
