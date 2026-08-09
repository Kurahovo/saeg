#pragma once
#include <vector>
#include <algorithm>
#include <cmath>
#include "saeg_program.hpp"

namespace saeg {

inline double tri_area2(const std::vector<Vec2>& V, int a, int b, int c) {
    return (V[b].x - V[a].x) * (V[c].y - V[a].y) - (V[b].y - V[a].y) * (V[c].x - V[a].x);
}
inline double crs(double ax,double ay,double bx,double by){return ax*by-ay*bx;}
inline bool in_tri(const std::vector<Vec2>& V, int p, int a, int b, int c) {
    double d1 = tri_area2(V, p, a, b), d2 = tri_area2(V, p, b, c), d3 = tri_area2(V, p, c, a);
    bool neg = (d1 < 0) || (d2 < 0) || (d3 < 0);
    bool pos = (d1 > 0) || (d2 > 0) || (d3 > 0);
    return !(neg && pos);
}
inline bool seg_cross(double ax,double ay,double bx,double by,double cx,double cy,double dx,double dy){
    double d1=crs(bx-ax,by-ay,cx-ax,cy-ay), d2=crs(bx-ax,by-ay,dx-ax,dy-ay);
    double d3=crs(dx-cx,dy-cy,ax-cx,ay-cy), d4=crs(dx-cx,dy-cy,bx-cx,by-cy);
    return ((d1>0&&d2<0)||(d1<0&&d2>0)) && ((d3>0&&d4<0)||(d3<0&&d4>0));
}

inline void earclip(std::vector<Vec2>& V, std::vector<int> poly, std::vector<int>& out) {
    if (poly.size() < 3) return;
    size_t guard = poly.size()*poly.size() + 10000;
    size_t i = 0, g = 0;
    while (poly.size() > 3 && g < guard) {
        size_t n = poly.size();
        int pi = poly[(i + n - 1) % n], ci = poly[i], ni = poly[(i + 1) % n];
        bool ear = tri_area2(V, pi, ci, ni) > 0;
        if (ear) {
            for (size_t k = 0; k < n; ++k) {
                int v = poly[k];
                if (v == pi || v == ci || v == ni) continue;
                if (in_tri(V, v, pi, ci, ni)) { ear = false; break; }
            }
        }
        if (ear) {
            out.push_back(pi); out.push_back(ci); out.push_back(ni);
            poly.erase(poly.begin() + i);
            if (i >= poly.size()) i = 0;
        } else i = (i + 1) % poly.size();
        ++g;
    }
    if (poly.size() == 3) { out.push_back(poly[0]); out.push_back(poly[1]); out.push_back(poly[2]); }
}

inline void triangulate(std::vector<Vec2> outer,
                        std::vector<std::vector<Vec2>> holes,
                        std::vector<Vec2>& V, std::vector<int>& out) {
    V.clear(); out.clear();
    if (outer.size() < 3) return;
    double a = 0;
    for (size_t i = 0; i < outer.size(); ++i) { size_t j = (i + 1) % outer.size(); a += outer[i].x * outer[j].y - outer[j].x * outer[i].y; }
    if (a < 0) std::reverse(outer.begin(), outer.end());
    for (auto& h : holes) {
        double ha = 0;
        for (size_t i = 0; i < h.size(); ++i) { size_t j = (i + 1) % h.size(); ha += h[i].x * h[j].y - h[j].x * h[i].y; }
        if (ha > 0) std::reverse(h.begin(), h.end());
    }
    std::vector<int> M;
    for (auto& p : outer) { V.push_back(p); M.push_back((int)V.size() - 1); }
    for (auto& h : holes) {
        size_t hi = 0;
        for (size_t k = 1; k < h.size(); ++k) if (h[k].x > h[hi].x) hi = k;
        auto visible = [&](int mi) {
            double hx = h[hi].x, hy = h[hi].y;
            double vx = V[M[mi]].x, vy = V[M[mi]].y;
            for (size_t e = 0; e < M.size(); ++e) {
                int a1 = M[e], b1 = M[(e + 1) % M.size()];
                if (a1 == M[mi] || b1 == M[mi]) continue;
                if (seg_cross(hx, hy, vx, vy, V[a1].x, V[a1].y, V[b1].x, V[b1].y)) return false;
            }
            return true;
        };
        int mi = -1; double best = 1e18;
        for (size_t k = 0; k < M.size(); ++k) {
            const Vec2& v = V[M[k]];
            if (v.x < h[hi].x - 1e-7) continue;
            double d = (v.x - h[hi].x) + 0.001 * std::fabs(v.y - h[hi].y);
            if (d < best && visible((int)k)) { best = d; mi = (int)k; }
        }
        if (mi < 0) { for (size_t k = 0; k < M.size(); ++k) if (visible((int)k)) { mi = (int)k; break; } }
        if (mi < 0) mi = 0;
        std::vector<int> NM;
        for (size_t k = 0; k <= (size_t)mi; ++k) NM.push_back(M[k]);
        for (size_t k = 0; k < h.size(); ++k) { V.push_back(h[(hi + k) % h.size()]); NM.push_back((int)V.size() - 1); }
        NM.push_back((int)(V.size() - h.size()));
        NM.push_back(M[mi]);
        for (size_t k = mi + 1; k < M.size(); ++k) NM.push_back(M[k]);
        M = NM;
    }
    earclip(V, M, out);
}

} // namespace saeg
