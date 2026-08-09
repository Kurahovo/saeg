#include <cstdio>
#include <vector>
#include <fstream>
#include <sstream>
#include "core/saeg_gcode.hpp"
#include "core/saeg_depth_region.hpp"
#include "core/saeg_triangulate.hpp"
#include "core/saeg_tess.hpp"
using namespace saeg;

struct Mesh{std::vector<float>V;std::vector<unsigned>I;};
static void addv(Mesh&m,double x,double y,double z,double nx,double ny,double nz){
 m.V.push_back((float)x);m.V.push_back((float)y);m.V.push_back((float)z);
 m.V.push_back((float)nx);m.V.push_back((float)ny);m.V.push_back((float)nz);}
static void add_tri(Mesh&m,Vec2 a,Vec2 b,Vec2 c,double z,double nx,double ny,double nz){
 unsigned base=m.V.size()/6;
 addv(m,a.x,a.y,z,nx,ny,nz);addv(m,b.x,b.y,z,nx,ny,nz);addv(m,c.x,c.y,z,nx,ny,nz);
 m.I.push_back(base);m.I.push_back(base+1);m.I.push_back(base+2);}
static void prism(Mesh&m,std::vector<Vec2>outer,std::vector<std::vector<Vec2>>holes,double zmin){
 std::vector<Vec2>V2;std::vector<int>T2;
 triangulate(outer,holes,V2,T2);
 unsigned base=m.V.size()/6;
 for(auto&p:V2)addv(m,p.x,p.y,0,0,0,1);
 for(size_t i=0;i+2<T2.size();i+=3){m.I.push_back(base+T2[i]);m.I.push_back(base+T2[i+1]);m.I.push_back(base+T2[i+2]);}
 unsigned bb=m.V.size()/6;
 for(auto&p:V2)addv(m,p.x,p.y,zmin,0,0,-1);
 for(size_t i=0;i+2<T2.size();i+=3){m.I.push_back(bb+T2[i]);m.I.push_back(bb+T2[i+2]);m.I.push_back(bb+T2[i+1]);}
 auto walls=[&](std::vector<Vec2>&loop){
  for(size_t i=0;i<loop.size();++i){Vec2 a=loop[i],b=loop[(i+1)%loop.size()];
   double dx=b.x-a.x,dy=b.y-a.y;double L=std::hypot(dx,dy);if(L<1e-9)continue;
   double nx=dy/L,ny=-dx/L;
   unsigned q=m.V.size()/6;
   addv(m,a.x,a.y,0,nx,ny,0);addv(m,b.x,b.y,0,nx,ny,0);
   addv(m,b.x,b.y,zmin,nx,ny,0);addv(m,a.x,a.y,zmin,nx,ny,0);
   m.I.push_back(q);m.I.push_back(q+1);m.I.push_back(q+2);
   m.I.push_back(q);m.I.push_back(q+2);m.I.push_back(q+3);}};
 walls(outer);for(auto&h:holes)walls(h);
}

int main(int argc,char**argv){
 const char*nc=argc>1?argv[1]:"sample4.nc";
 double R=argc>2?atof(argv[2]):4;
 std::ifstream fi(nc);Scene sc0;std::vector<ToolMove>mv;
 parse_gcode(fi,sc0,R,0.004,&mv);
 double x0=1e18,y0=1e18,x1=-1e18,y1=-1e18,zmin=0;
 for(auto&m:mv){x0=std::min(x0,m.x);y0=std::min(y0,m.y);x1=std::max(x1,m.x);y1=std::max(y1,m.y);zmin=std::min(zmin,m.z);}
 double M=10;x0-=M;y0-=M;x1+=M;y1+=M;
 struct Seg{double z,r;std::vector<Vec2>p;};std::vector<Seg>segs;bool nn=true;
 for(auto&m:mv){ if(m.t==0){nn=true;continue;} if(m.z>=0){nn=true;continue;}
  if(segs.empty()||nn||segs.back().z!=m.z||segs.back().r!=m.r){segs.push_back({m.z,m.r,{}});nn=false;}
  segs.back().p.push_back({m.x,m.y});}
 Scene sc=create_stock_scene(x0,y0,x1,y1);
 for(auto&sg:segs)if(sg.p.size()>=2){auto c=polyline_to_capsules_extended(sg.p,sg.r,sg.r*0.01);apply_capsules_operation(sc,c,sg.z);}
 Mesh mesh;
 std::vector<std::vector<Vec2>>holes,islands;
 for(auto&r:sc.regions){auto loops=build_capsule_union_region(r.capsules);
  for(auto&loop:loops){auto pts=sample_loop(loop,12);if(pts.size()<3)continue;
   double a=polygon_area(pts);if(fabs(a)<2)continue;
   if(a>=0)holes.push_back(pts);else islands.push_back(pts);}}
 std::vector<Vec2>outer={{x0,y0},{x1,y0},{x1,y1},{x0,y1}};
 prism(mesh,outer,holes,zmin);
 for(auto&isl:islands)prism(mesh,isl,{},zmin);
 std::ofstream fo("native/frame_data.h");
 fo<<"#pragma once\nstatic const float VERTS[]={";
 for(size_t i=0;i<mesh.V.size();++i){if(i)fo<<",";fo<<mesh.V[i];}
 fo<<"};\nstatic const unsigned int IDX[]={";
 for(size_t i=0;i<mesh.I.size();++i){if(i)fo<<",";fo<<mesh.I[i];}
 fo<<"};\nstatic const int NVERTS="<<mesh.V.size()/6<<";\nstatic const int NIDX="<<mesh.I.size()<<";\n";
 printf("verts=%d tris=%d\n",(int)(mesh.V.size()/6),(int)(mesh.I.size()/3));
 return 0;
}
