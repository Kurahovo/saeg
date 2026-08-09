#pragma once
#include <array>

#include <sstream>
#include <cctype>
#include <cstdlib>
#include <cmath>

#include "saeg_program.hpp"

namespace saeg {

struct ToolMove {
    double x, y, z, r, f;
    int t;
    double gt;
};

inline bool parse_gcode(std::istream& in, Scene& s, double tool_radius,
                        double arc_tol = 0.004,
                        std::vector<ToolMove>* moves = nullptr) {
    std::string line;
    Vec2 cur{0.0, 0.0};
    double z = s.top_z;
    double cur_r = tool_radius;
    double cur_f = 100.0;
    std::vector<Vec2> path;

    auto rec = [&](double x, double y, double zz, int t) {
        if (moves) moves->push_back({x, y, zz, cur_r, cur_f, t, 0.0});
    };
    rec(0.0, 0.0, z, 0);

    auto flush = [&]() {
        if (path.size() >= 2 && z < s.top_z) apply_depth_path_operation(s, path, cur_r, z);
        path.clear();
    };

    while (std::getline(in, line)) {
        std::istringstream ls(line);
        std::string word;
        int g = -1;
        double x = cur.x, y = cur.y, nz = z, I = 0, J = 0;
        bool has_xy=false, has_ij=false, has_d=false; double dval=0;

        while (ls >> word) {
            const char* vp = word.c_str() + 1;
            if (*vp == '=') ++vp;
            double val = std::atof(vp);
            char c = (char)std::toupper((unsigned char)word[0]);
            if (c=='G') g=(int)val;
            else if (c=='X'){x=val;has_xy=true;}
            else if (c=='Y'){y=val;has_xy=true;}
            else if (c=='Z') nz=val;
            else if (c=='I'){I=val;has_ij=true;}
            else if (c=='J'){J=val;has_ij=true;}
            else if (c=='F') cur_f = val>0?val:cur_f;
            else if (c=='D'){dval=val;has_d=true;}
        }

        if (has_d){ flush(); cur_r=dval*0.5; }

        if (g==0){
            flush(); cur.x=x; cur.y=y; rec(cur.x,cur.y,z,0);
        } else if (g==1){
            if (nz!=z){ flush(); z=nz; path.push_back(cur); rec(cur.x,cur.y,z,1); }
            if (has_xy){
                if (path.empty()) path.push_back(cur);
                double len=std::hypot(x-cur.x,y-cur.y);
                int n=(int)std::ceil(len/2.0); if(n<1)n=1;
                for(int k=1;k<=n;++k){
                    Vec2 pt{cur.x+(x-cur.x)*k/n, cur.y+(y-cur.y)*k/n};
                    path.push_back(pt); rec(pt.x,pt.y,z,1);
                }
                cur.x=x; cur.y=y;
            }
        } else if (g==2||g==3){
            bool helix=(nz!=z);
            if (helix) flush();
            double z0=z, z1=nz;
            if (has_xy&&has_ij){
                if (path.empty()) path.push_back(cur);
                Vec2 center{cur.x+I,cur.y+J};
                double r=dist(cur,center);
                if (r>1e-9){
                    double a0=std::atan2(cur.y-center.y,cur.x-center.x);
                    double a1=std::atan2(y-center.y,x-center.x);
                    double two_pi=2*PI, da=a1-a0;
                    if(g==3){while(da<=0)da+=two_pi;while(da>two_pi)da-=two_pi;}
                    else{while(da>=0)da-=two_pi;while(da<-two_pi)da+=two_pi;}
                    double step=2*std::acos(std::max(-1.0,std::min(1.0,1-arc_tol/r)));
                    int n=(int)std::ceil(std::fabs(da)/step); if(n<1)n=1;
                    for(int k=1;k<=n;++k){
                        double ang=a0+da*(double)k/n;
                        Vec2 pt{center.x+r*std::cos(ang),center.y+r*std::sin(ang)};
                        double zc=helix?(z0+(z1-z0)*k/n):z0;
                        double qz=helix?std::floor(zc):z0;
                        path.push_back(pt); rec(pt.x,pt.y,qz,2);
                    }
                }
            }
            if (helix){ z=nz; flush(); }
            cur.x=x; cur.y=y;
        }
    }
    flush();
    return true;
}

} // namespace saeg
