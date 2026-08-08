#!/bin/sh

set -e

tests="
test_saeg_math
test_saeg_curve
test_saeg_intersect
test_saeg_capsule
test_saeg_trim
test_saeg_boolean
test_saeg_scene
test_saeg_depth
test_saeg_circle
test_saeg_hole
test_saeg_mixed
test_saeg_region
test_saeg_path
test_saeg_path_joint
test_saeg_mixed_depth
test_saeg_operation
test_saeg_region_manager
test_saeg_svg
test_saeg_svg_shaded
test_saeg_depth_region
test_saeg_holes_paths
test_saeg_simplify
test_saeg_grid
test_saeg_program
test_saeg_gcode
test_saeg_macro
test_saeg_robust
test_saeg_g2g3
test_saeg_arccap
test_saeg_arccap_cw
test_saeg_report
test_saeg_tool
test_saeg_stress
test_saeg_tess
"

for t in $tests; do
    echo "== $t"
    clang++ -std=c++17 -O2 "$t.cpp" -o "$t"
    "./$t" > /dev/null || { echo "FAILED: $t"; exit 1; }
    echo "OK: $t"
done

echo "ALL CORE TESTS DONE"
