#include "core/saeg_triangulate.hpp"
using namespace saeg;
int main() {
    std::vector<Vec2> outer = {{0,0},{100,0},{100,100},{0,100}};
    std::vector<std::vector<Vec2>> holes = {{{40,40},{60,40},{60,60},{40,60}}};
    std::vector<Vec2> V; std::vector<int> T;
    triangulate(outer, holes, V, T);
    double a = 0;
    for (size_t i = 0; i + 2 < T.size(); i += 3) a += tri_area2(V, T[i], T[i+1], T[i+2]) * 0.5;
    printf("verts=%d tris=%d area=%.2f expect=9600.00\n", (int)V.size(), (int)(T.size()/3), a);
    return 0;
}
