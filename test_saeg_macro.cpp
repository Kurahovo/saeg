#include <cstdio>
#include <sstream>

#include "core/saeg_macro.hpp"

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
    const char* macro_text =
        "N10 R1=0\n"
        "N20 G0 X0 Y=R1\n"
        "N30 G1 Z-5\n"
        "N40 G1 X50 Y=R1\n"
        "N50 R1=R1+10\n"
        "N60 IF R1<50 GOTO 20\n";

    std::istringstream in(macro_text);
    std::ostringstream expanded;

    bool ok = expand_macro(in, expanded);
    printf("%s", expanded.str().c_str());

    check(ok, "macro expanded");

    Scene s = create_stock_scene(-20.0, -20.0, 80.0, 80.0);

    std::istringstream g(expanded.str());

    parse_gcode(g, s, 5.0);
    printf("cuts=%d regions=%d caps=%d\n", (int)s.cuts.size(), (int)s.regions.size(), (int)(s.regions.empty() ? 0 : s.regions[0].capsules.size()));
    for (const auto& cc : s.cuts) printf("cap %.0f,%.0f -> %.0f,%.0f\n", cc.cap.a.x, cc.cap.a.y, cc.cap.b.x, cc.cap.b.y);

    check(s.regions.size() == 1, "one merged region");

    check(near_eq(height_at_scene(s, {25.0, 0.0}), -5.0), "row 0");
    check(near_eq(height_at_scene(s, {25.0, 20.0}), -5.0), "row 20");
    check(near_eq(height_at_scene(s, {25.0, 40.0}), -5.0), "row 40");
    check(near_eq(height_at_scene(s, {70.0, 20.0}), 0.0), "outside");

    if (failures == 0) {
        printf("ALL TESTS PASS\n");
    } else {
        printf("FAILURES: %d\n", failures);
    }

    return failures;
}
