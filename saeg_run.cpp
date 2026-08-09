#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <sstream>
#include <chrono>

#include "core/saeg_macro.hpp"
#include "core/saeg_svg_filled.hpp"
#include "core/saeg_svg_mesh.hpp"
#include "core/saeg_svg_iso.hpp"
#include "core/saeg_mesh_json.hpp"
#include "core/saeg_sim3d.hpp"
#include "core/saeg_report.hpp"

using namespace saeg;

int main(int argc, char** argv) {
    if (argc < 2) {
        printf("usage: saeg_run <file.nc> [tool_radius] [out.svg] [arc_tol]\n");
        return 1;
    }

    double radius = argc > 2 ? std::atof(argv[2]) : 5.0;
    const char* out = argc > 3 ? argv[3] : "saeg_out.svg";
    double tol = argc > 4 ? std::atof(argv[4]) : 0.02;

    std::ifstream fin(argv[1]);

    if (!fin) {
        printf("cannot open %s\n", argv[1]);
        return 1;
    }

    std::ostringstream exp;
    expand_macro(fin, exp);

    Scene s = create_stock_scene(-40.0, -40.0, 120.0, 120.0);

    std::istringstream gin(exp.str());

    double t0 = std::chrono::duration<double, std::milli>(
        std::chrono::steady_clock::now().time_since_epoch()).count();

    std::vector<ToolMove> moves;
    parse_gcode(gin, s, radius, tol, &moves);
    for(auto&m:moves)m.f=std::min(m.f,10000.0);

    double t1 = std::chrono::duration<double, std::milli>(
        std::chrono::steady_clock::now().time_since_epoch()).count();

    write_scene_svg_filled(s, out);
    write_scene_svg_mesh(s, "part_mesh.svg");
    write_scene_svg_iso(s, "part_iso.svg");
    write_scene_viewer(s, "part_view.html");
    write_scene_sim(s, moves, "simv9.html");

    Report rep = make_report(s, 1.0);

    printf("tol=%.3f regions=%d edges=%d cuts=%d time=%.1f ms\n",
           tol,
           static_cast<int>(s.regions.size()),
           static_cast<int>(s.edges.size()),
           static_cast<int>(s.cuts.size()),
           t1 - t0);

    printf("removed_area=%.1f volume=%.1f min_z=%.1f\n",
           rep.removed_area, rep.volume, rep.min_z);

    if (rep.has_cut) {
        printf("bbox=%.1f,%.1f .. %.1f,%.1f\n",
               rep.bbox_x0, rep.bbox_y0, rep.bbox_x1, rep.bbox_y1);
    }

    printf("wrote %s\n", out);

    return 0;
}
