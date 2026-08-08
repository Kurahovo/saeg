#include <cstdio>
#include <cmath>
#include <vector>

struct Vec2 {
    double x;
    double y;
};

enum CurveType {
    CURVE_LINE,
    CURVE_ARC
};

struct Curve {
    CurveType type;

    Vec2 p1;
    Vec2 p2;

    Vec2 center;
    double radius;

    double a0;
    double a1;
};

const double PI = std::acos(-1.0);
const double TWO_PI = 2.0 * PI;

bool near_eq(double a, double b) {
    return std::fabs(a - b) <= 1e-7;
}

bool near_vec(Vec2 a, Vec2 b) {
    return near_eq(a.x, b.x) && near_eq(a.y, b.y);
}

double norm_angle(double a) {
    a = std::fmod(a, TWO_PI);

    if (a < 0.0) {
        a += TWO_PI;
    }

    return a;
}

Vec2 point_at_angle(Vec2 center, double radius, double angle) {
    angle = norm_angle(angle);

    return {center.x + radius * std::cos(angle),
            center.y + radius * std::sin(angle)};
}

Curve make_line(Vec2 p1, Vec2 p2) {
    Curve c;

    c.type = CURVE_LINE;

    c.p1 = p1;
    c.p2 = p2;

    c.center = {0.0, 0.0};
    c.radius = 0.0;

    c.a0 = 0.0;
    c.a1 = 0.0;

    return c;
}

Curve make_arc_angles(Vec2 center, double radius, double a0, double a1) {
    Curve c;

    c.type = CURVE_ARC;

    c.center = center;
    c.radius = radius;

    c.a0 = norm_angle(a0);
    c.a1 = norm_angle(a1);

    c.p1 = point_at_angle(center, radius, c.a0);
    c.p2 = point_at_angle(center, radius, c.a1);

    return c;
}

Curve make_arc_points(Vec2 center, double radius, Vec2 start, Vec2 end) {
    double a0 = std::atan2(start.y - center.y, start.x - center.x);
    double a1 = std::atan2(end.y - center.y, end.x - center.x);

    return make_arc_angles(center, radius, a0, a1);
}

Vec2 curve_start(const Curve& c) {
    if (c.type == CURVE_LINE) {
        return c.p1;
    }

    return point_at_angle(c.center, c.radius, c.a0);
}

Vec2 curve_end(const Curve& c) {
    if (c.type == CURVE_LINE) {
        return c.p2;
    }

    return point_at_angle(c.center, c.radius, c.a1);
}

std::vector<Curve> make_circle_curves(Vec2 c, double r) {
    std::vector<Curve> curves;

    curves.push_back(make_arc_angles(c, r, 0.0, PI));
    curves.push_back(make_arc_angles(c, r, PI, 0.0));

    return curves;
}

std::vector<Curve> make_capsule_curves(Vec2 a, Vec2 b, double r) {
    std::vector<Curve> curves;

    double dx = b.x - a.x;
    double dy = b.y - a.y;

    double len = std::sqrt(dx * dx + dy * dy);

    if (len < 1e-12) {
        return make_circle_curves(a, r);
    }

    Vec2 n;
    n.x = -dy / len;
    n.y = dx / len;

    Vec2 a1{a.x + n.x * r, a.y + n.y * r};
    Vec2 b1{b.x + n.x * r, b.y + n.y * r};

    Vec2 b2{b.x - n.x * r, b.y - n.y * r};
    Vec2 a2{a.x - n.x * r, a.y - n.y * r};

    curves.push_back(make_line(a2, b2));
    curves.push_back(make_arc_points(b, r, b2, b1));
    curves.push_back(make_line(b1, a1));
    curves.push_back(make_arc_points(a, r, a1, a2));

    return curves;
}

bool is_loop_closed(const std::vector<Curve>& loop) {
    if (loop.empty()) {
        return false;
    }

    return near_vec(curve_end(loop.back()), curve_start(loop.front()));
}

std::vector<std::vector<Curve>> assemble_loops(std::vector<Curve> pieces) {
    std::vector<std::vector<Curve>> loops;

    while (!pieces.empty()) {
        std::vector<Curve> loop;

        loop.push_back(pieces.back());
        pieces.pop_back();

        bool changed = true;

        while (changed) {
            changed = false;

            Vec2 target = curve_end(loop.back());

            for (std::size_t i = 0; i < pieces.size(); ++i) {
                if (near_vec(curve_start(pieces[i]), target)) {
                    loop.push_back(pieces[i]);
                    pieces.erase(pieces.begin() + i);
                    changed = true;
                    break;
                }
            }
        }

        loops.push_back(loop);
    }

    return loops;
}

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
    Vec2 a{100.0, 100.0};
    Vec2 b{300.0, 250.0};

    double r = 2.5;

    std::vector<Curve> capsule_curves = make_capsule_curves(a, b, r);

    std::vector<Curve> shuffled_capsule;

    shuffled_capsule.push_back(capsule_curves[2]);
    shuffled_capsule.push_back(capsule_curves[0]);
    shuffled_capsule.push_back(capsule_curves[3]);
    shuffled_capsule.push_back(capsule_curves[1]);

    std::vector<std::vector<Curve>> capsule_loops = assemble_loops(shuffled_capsule);

    check(capsule_loops.size() == 1, "capsule loop assembled count");

    if (!capsule_loops.empty()) {
        check(capsule_loops[0].size() == 4, "capsule loop size");
        check(is_loop_closed(capsule_loops[0]), "capsule loop closed");
    }

    Vec2 c{250.0, 250.0};

    std::vector<Curve> circle_curves = make_circle_curves(c, 10.0);

    std::vector<Curve> shuffled_circle;

    shuffled_circle.push_back(circle_curves[1]);
    shuffled_circle.push_back(circle_curves[0]);

    std::vector<std::vector<Curve>> circle_loops = assemble_loops(shuffled_circle);

    check(circle_loops.size() == 1, "circle loop assembled count");

    if (!circle_loops.empty()) {
        check(circle_loops[0].size() == 2, "circle loop size");
        check(is_loop_closed(circle_loops[0]), "circle loop closed");
    }

    if (failures == 0) {
        printf("ALL TESTS PASS\n");
    } else {
        printf("FAILURES: %d\n", failures);
    }

    return failures;
}
